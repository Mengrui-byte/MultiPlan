"""Run a multi-deck preview from case configuration to checked artifacts."""

import hashlib
import json
from time import sleep
from collections import Counter
from dataclasses import asdict
from datetime import datetime, timedelta, timezone
from pathlib import Path

import OCC
from OCC.Core.TopAbs import TopAbs_FACE

from jicang.hull_plane_facesV2 import count_faces, read_iges, write_iges
from jicang.platform_compartment_linesV2 import build_overlay, edge_length, unique_subshapes

from .bulkhead_stiffeners import build_bulkhead_stiffeners
from .compartment_faces import deduplicate_compartment_faces
from .compartments import build_compartment_stiffeners
from .edge_trim import EdgeFinisher
from .export import edge_endpoints, export_preview, export_review_iges
from .frames import build_frame_sides
from .geometry import build_base_deck, build_beam_web, build_lines, compound, cut_deck_panels, opening_cutters
from .hull_reference import build_hull_inward_reference
from .model import Component, DeckBuild, LineSegment, load_case
from .overview import build_bulkheads, build_piece, check_panel_ranges, deck_pieces, panel_id, with_deck_span
from .profile_segmentation import trim_overlay_overrun
from .scene import collect_components, line_component


def write_manifest(run_dir: Path, manifest: dict) -> None:
    temporary = run_dir / "manifest.json.tmp"
    temporary.write_text(json.dumps(manifest, ensure_ascii=False, indent=2, default=str) + "\n", encoding="utf-8")
    # A short-lived Windows reader can prevent a replace during a progress update.
    for attempt in range(7):
        try:
            temporary.replace(run_dir / "manifest.json")
            break
        except PermissionError:
            if attempt==6:
                raise
            sleep(.05 * 2**attempt)


def _line_record(line, index):
    return {"id": line.id, "kind": line.kind, "geometry_index": index,
            "candidate_id": line.candidate.id if line.candidate else None,
            "host_face_id": line.host_face_id, "endpoints_mm": edge_endpoints(line.edge)}


def _attach_geometry_indexes(records, registry, builds, rooms):
    indices = {component.id: index for index, component in enumerate(registry)}
    for record, deck in zip(records["decks"], builds, strict=True):
        record["panel"]["geometry_index"] = indices[deck.case.panel_id]
        record["lines"] = [_line_record(line, indices[line.id]) for line in deck.lines]
    for kind in ("transverse_frames", "longitudinal_beam_webs", "watertight_bulkheads", "longitudinal_bulkheads"):
        for record in records.get(kind, ()):
            if "id" in record:
                record["geometry_index"] = indices[record["id"]]
    for record, room in zip(records["compartments"], rooms, strict=True):
        record["faces"] = [
            {"id": piece.id, "source_face_id": piece.source_id, "geometry_index": indices[piece.id]}
            for piece in room.faces
        ]
        record["lines"] = [_line_record(line, indices[line.id]) for line in room.lines]
        record["rules"] = list(room.rule_statistics)
    for record in records.get("watertight_bulkhead_stiffeners", ()):
        record["host_geometry_index"] = indices[record["host_face_id"]]
        for line in record["lines"]:
            line["geometry_index"] = indices[line["id"]]


def run_pipeline(case_path: Path, output_root: Path, *, confirmed_rules=None) -> Path:
    case_path = case_path.resolve()
    case = load_case(case_path)
    run_id = datetime.now(timezone(timedelta(hours=8))).strftime("%Y%m%d_%H%M%S_%f")
    run_dir = output_root.resolve() / f"{case_path.stem}_{run_id}"
    run_dir.mkdir(parents=True, exist_ok=False)
    case_record = asdict(case)
    skipped_components = case_record.pop("skipped_components")
    manifest = {
        "schema_version": 3,
        "status": "running",
        "units": "mm",
        "occ_version": OCC.VERSION,
        "case": case_record,
        "deck_selection": {
            "selected_decks": [deck.panel_id for deck in case.decks],
            "skipped_components": skipped_components,
        },
        "pending_layout_regions": [
            {"panel_id": deck.panel_id, "kind": "deck_longitudinal",
             "beyond_abs_y_mm": deck.confirmed_longitudinal_extent_mm,
             "status": "requires_outboard_layout_rule"}
            for deck in case.decks if deck.confirmed_longitudinal_extent_mm is not None
        ],
        "hull_inward_reference": None,
        "inputs": {},
        "stage": "read_inputs",
        "components": {
            "geometry": "geometry.brep", "decks": [],
            "transverse_frames": [], "longitudinal_beam_webs": [], "compartments": [],
        },
    }
    tolerance, overview = case.tolerance_mm, case.overview
    if overview:
        manifest["schema_version"] = 4
        manifest["components"].pop("geometry")
        manifest["preview_parameters"] = {
            "hull_verified_x_mm": overview.hull_coverage_x_mm,
            "coverage_basis": "采用本船壳已验证可闭合截面范围，扩展时核对新船壳及此范围配置。",
            "double_bottom_xz_mm": overview.bottom_profile_xz_mm,
            "double_bottom_y_clip_mm": next((deck.y_bounds_mm for deck in case.decks
                                              if deck.panel_id == overview.bottom_panel_id), None),
            "double_bottom_basis": "四个中纵剖面拐点按两段斜坡连接，Y 向暂随船壳裁切，两端平段暂延伸到配置端点。",
            "watertight_bulkhead_basis": "水密肋位取自配置表，上缘接配置的甲板。未指定下界板面时，两侧及底边沿原船壳横截面闭合。",
            "upper_deck_basis": ("按 YZ 折线建立三片梁拱，沿用原甲板平面收边范围。"
                                 if overview.upper_profile_yz_mm else "按配置标高建立平板。"),
            "upper_profile_yz_mm": overview.upper_profile_yz_mm,
            "excluded_panel_ids": ["FLOOR_Z5195"],
        }
    try:
        for path in (case_path, case.hull_igs, case.opening_igs, case.rule_source,
                     case.compartment_rule_source, overview.profile_rules_source if overview else None,
                     *case.compartments):
            if path is not None:
                with path.open("rb") as stream:
                    digest = hashlib.sha256()
                    while chunk := stream.read(1024 * 1024):
                        digest.update(chunk)
                    manifest["inputs"][str(path)] = digest.hexdigest()
        package_dir = Path(__file__).resolve().parent
        algorithm_paths = list(package_dir.glob("*.py")) + [
            package_dir.parent / "jicang" / name for name in (
                "apply_openings.py", "fine1010.py", "hull_plane_facesV2.py",
                "platform_compartment_linesV2.py", "u_section_facesv3.py",
            )
        ]
        manifest["algorithms"] = {
            str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(algorithm_paths)
        }
        write_manifest(run_dir, manifest)
        for skipped in case.skipped_components:
            reason = f"未选甲板 {', '.join(skipped.unselected_deck_ids)}"
            if skipped.skipped_frame_id:
                reason += f"，关联强框 {skipped.skipped_frame_id} 已跳过"
            print(f"跳过 {skipped.id}：{reason}。", flush=True)
        hull = read_iges(case.hull_igs)
        cutters = opening_cutters(read_iges(case.opening_igs), tolerance) if case.opening_igs else ()
        chambers = []
        for path in case.compartments:
            shape = read_iges(path)
            if not count_faces(shape):
                raise ValueError(f"舱室输入没有可用于求交的面：{path}")
            chambers.append(shape)
        chamber_shape = compound(chambers) if chambers else None
        compartment_sources = tuple(zip(case.compartments, chambers, strict=True))

        decks = case.decks
        if overview:
            decks, manifest["panel_ranges"] = deck_pieces(decks, hull, overview, tolerance,
                                                         stations=case.profile_stations)
        boundary_settings = case.deck_boundary_trim
        boundary_reports = {}
        fr_shapes = []
        original_deck_faces = {}
        if boundary_settings is not None:
            from .deck_boundary import DeckBoundaryTrimmer

            boundary_trimmer = DeckBoundaryTrimmer(hull, tolerance)
            manifest["deck_boundary_trim"] = boundary_reports
        bases, resolved_decks = [], []
        for deck in decks:
            manifest["active_panel"] = deck.panel_id
            manifest["stage"] = "build_base_deck"
            builder = build_piece if overview else build_base_deck
            base = builder(hull, deck, tolerance)
            raw_deck = base
            if boundary_settings is not None and boundary_settings.applies_to(deck, tolerance):
                manifest["stage"] = "trim_deck_boundary"
                original = base.face
                base, report = boundary_trimmer.trim(
                    deck, base, case.profile_stations, boundary_settings, fr_shapes=fr_shapes,
                )
                boundary_reports[deck.panel_id] = report
                if report["status"] == "applied":
                    original_deck_faces[deck.panel_id] = original
                    if fr := report.get("fr_boundary"):
                        start = fr["active_x_mm"][0]
                        if start > deck.x_bounds_mm[0] + tolerance:
                            deck = with_deck_span(deck, start, deck.x_bounds_mm[1])
                        if reason := fr.get("template_skip_reason"):
                            print(f"{deck.panel_id} 已按起始肋位截断，模板未应用（{reason}）。", flush=True)
                    print(f"{deck.panel_id} 边界裁剪 {report['removed_area_mm2'] / 1e6:.3f} m²。", flush=True)
                else:
                    print(f"{deck.panel_id} 边界裁剪保留原面：{report['reason']}。", flush=True)
            if overview and deck.panel_id == overview.upper_panel_id and overview.upper_profile_yz_mm:
                from .camber import build_camber
                manifest["stage"] = "build_camber"
                trimmed = base if deck.panel_id in original_deck_faces else None
                manifest["upper_deck_pieces"] = []
                for piece, result, untrimmed in build_camber(
                        hull, deck, raw_deck, trimmed, overview.upper_profile_yz_mm, tolerance):
                    resolved_decks.append(piece)
                    bases.append(result)
                    original_deck_faces[piece.panel_id] = untrimmed
                    manifest["upper_deck_pieces"].append({
                        "id":piece.panel_id, "profile_yz_mm":piece.camber_yz_mm,
                        "area_mm2":result.area,
                    })
                continue
            resolved_decks.append(deck)
            bases.append(base)
        decks = tuple(resolved_decks)
        manifest.pop("active_panel", None)
        if fr_shapes:
            manifest["stage"] = "export_deck_boundary_fr"
            write_iges(compound(fr_shapes), run_dir / "deck_boundary_fr.igs")
            manifest["deck_boundary_fr_file"] = "deck_boundary_fr.igs"
        manifest["stage"] = "match_and_cut_openings"
        write_manifest(run_dir, manifest)
        cut_results = cut_deck_panels(
            tuple((deck, base.face) for deck, base in zip(decks, bases)), cutters, tolerance,
        )
        bulkheads = ()
        longitudinal_walls = ()
        faces_by_room = {}
        if overview:
            deck_faces = tuple((deck, face) for deck, (face, _) in zip(decks, cut_results))
            manifest["stage"] = "verify_deck_seams"
            manifest["upper_deck_seams"] = []
            manifest["double_bottom_seams"] = check_panel_ranges(
                deck_faces, manifest["panel_ranges"], tolerance, boundary_reports=boundary_reports,
                upper_seams=manifest["upper_deck_seams"],
            )
            upper_panels = {wall.upper_panel_id for wall in (*overview.watertight_bulkheads,
                                                             *overview.longitudinal_bulkheads)}
            original_support_decks = tuple((deck, original_deck_faces[deck.panel_id]) for deck in decks
                                           if panel_id(deck) in upper_panels and deck.panel_id in original_deck_faces)
            original_support_faces = {
                deck.panel_id: face for (deck, _), (face, _) in
                zip(original_support_decks, cut_deck_panels(original_support_decks, cutters, tolerance))
            } if original_support_decks else {}
            manifest["stage"] = "build_watertight_bulkheads"
            bulkheads, manifest["components"]["watertight_bulkheads"] = build_bulkheads(
                hull, deck_faces, compartment_sources, overview, tolerance,
                original_support_faces=original_support_faces,
            )
            print(f"双层底已核对 {len(manifest['double_bottom_seams'])} 条接缝，水密舱壁生成 {len(bulkheads)} 道。", flush=True)
            if overview.longitudinal_bulkheads:
                from .longitudinal_bulkheads import build_longitudinal_bulkheads

                manifest["stage"] = "build_longitudinal_bulkheads"
                longitudinal_walls, manifest["longitudinal_bulkhead_ranges"] = build_longitudinal_bulkheads(
                    hull, deck_faces, overview, case.profile_stations, tolerance,
                    original_support_faces=original_support_faces,
                )
                manifest["components"]["longitudinal_bulkheads"] = [
                    {"id": wall.id, **wall.attributes} for wall in longitudinal_walls
                ]
                print(f"纵舱壁已生成 {len(longitudinal_walls)} 片。", flush=True)
            if compartment_sources:
                manifest["stage"] = "deduplicate_compartment_faces"
                plates = [(deck.panel_id, face) for deck, face in deck_faces]
                plates.extend((wall.id, wall.shape) for wall in bulkheads)
                plates.extend((wall.id, wall.shape) for wall in longitudinal_walls)
                faces_by_room, report = deduplicate_compartment_faces(
                    tuple((source.stem, tuple(unique_subshapes(shape, TopAbs_FACE)))
                          for source, shape in compartment_sources), plates, tolerance,
                )
                manifest["compartment_face_deduplication"] = report
                counts = report["counts"]
                print(f"舱室面去重后保留 {counts['retained_faces']} 片，"
                      f"移除 {counts['fully_removed_faces']} 个整面，裁剪 {counts['partially_trimmed_faces']} 个面。",
                      flush=True)
        edge_finisher = EdgeFinisher(
            hull, tolerance, case.hull_edge_termination, bulkheads=bulkheads,
            forward_reference_x=overview.hull_coverage_x_mm[0] if overview else None,
        )
        manifest["edge_trimming"] = {"events": edge_finisher.events}
        bulkhead_stiffeners = ()
        longitudinal_builds = ()
        if bulkheads:
            manifest["stage"] = "build_watertight_bulkhead_stiffeners"
            bulkhead_stiffeners, manifest["components"]["watertight_bulkhead_stiffeners"] = (
                build_bulkhead_stiffeners(bulkheads, case.compartment_rules, edge_finisher, tolerance)
            )
            print(f"水密横舱壁生成 {len(bulkhead_stiffeners)} 段竖筋线。", flush=True)
        if longitudinal_walls:
            from .longitudinal_bulkheads import build_longitudinal_bulkhead_stiffeners

            manifest["stage"] = "build_longitudinal_bulkhead_stiffeners"
            longitudinal_builds = build_longitudinal_bulkhead_stiffeners(
                longitudinal_walls, case.compartment_rules, edge_finisher, tolerance,
            )
        builds = []
        for deck, base, (face, openings) in zip(decks, bases, cut_results):
            manifest["active_panel"] = deck.panel_id
            manifest["stage"] = "build_lines"
            lines = build_lines(face, deck, tolerance, edge_finisher=edge_finisher) if case.deck_stiffeners else ()
            overlay_stats = None
            if chamber_shape is not None and case.compartment_overlay:
                manifest["stage"] = "compartment_overlay"
                _, edges, overlay_stats = build_overlay(chamber_shape, face, tolerance=tolerance)
                if (boundary_settings is not None and deck.panel_id in original_deck_faces
                        and panel_id(deck) in boundary_settings.fr_ranges):
                    edges = [trim_overlay_overrun(edge, tolerance) for edge in edges]
                    overlay_stats["line_length_mm"] = sum(edge_length(edge) for edge in edges)
                edges.sort(key=edge_endpoints)
                lines += tuple(
                    LineSegment(f"{deck.panel_id}-CL-{index:03d}", "compartment_boundary", edge)
                    for index, edge in enumerate(edges, 1)
                )
            builds.append(DeckBuild(deck, face, openings, lines))
            manifest["components"]["decks"].append({
                "panel": {"id": deck.panel_id, "owner_id": panel_id(deck), "z_mm": deck.z_mm,
                          "z_end_mm": deck.z_end_mm, "x_bounds_mm": deck.x_bounds_mm,
                          "camber_yz_mm":deck.camber_yz_mm},
                "base_deck": asdict(base.diagnostics),
                "openings": [
                    {"id": opening.id, "source_wire_index": opening.source_wire_index,
                     "removed_area_mm2": opening.removed_area_mm2}
                    for opening in openings
                ],
                "compartment_overlay": overlay_stats,
            })

        manifest.pop("active_panel", None)
        decks_by_id = {build.case.panel_id: build for build in builds}
        frame_sides = []
        for frame in case.transverse_frames:
            manifest["stage"] = "build_transverse_frame"
            manifest["active_frame"] = frame.id
            lower = decks_by_id[frame.lower_panel_id]
            upper = decks_by_id[frame.upper_panel_id]
            sides = build_frame_sides(hull, frame, lower, upper, tolerance)
            frame_sides.extend(sides)
            for side in sides:
                manifest["components"]["transverse_frames"].append({
                    "id": side.id, "side": side.side,
                    "station_id": frame.station_id, "x_mm": frame.x_mm, "depth_mm": frame.depth_mm,
                    "lower_panel_id": frame.lower_panel_id, "upper_panel_id": frame.upper_panel_id,
                    "z_bounds_mm": [lower.case.z_mm, upper.case.z_mm],
                    "lower_contact_mm": side.lower_contact_mm, "upper_contact_mm": side.upper_contact_mm,
                })
        manifest.pop("active_frame", None)

        frames_by_side = {(side.case.id, side.side): side for side in frame_sides}
        beam_webs = []
        for beam in case.longitudinal_beam_webs:
            manifest["stage"] = "build_longitudinal_beam_web"
            manifest["active_beam_web"] = beam.id
            deck = decks_by_id[beam.panel_id]
            side = "Y_POS" if beam.y_mm > 0 else "Y_NEG"
            frame = frames_by_side[beam.end_frame_id, side]
            web = build_beam_web(hull, beam, deck, frame, tolerance)
            beam_webs.append(web)
            manifest["components"]["longitudinal_beam_webs"].append({
                **asdict(beam), "end_frame_side_id": frame.id,
                "end_x_mm": frame.case.x_mm, "deck_z_mm": deck.case.z_mm,
                "deck_contact_mm": web.deck_contact_mm, "frame_contact_mm": web.frame_contact_mm,
            })
        manifest.pop("active_beam_web", None)

        compartment_builds = []
        if overview or case.compartment_rules:
            for source, shape in compartment_sources:
                manifest["stage"] = "build_compartment_stiffeners"
                manifest["active_compartment"] = source.stem
                write_manifest(run_dir, manifest)
                room = build_compartment_stiffeners(
                    source, shape, case.compartment_rules, tolerance, edge_finisher=edge_finisher,
                    face_pieces=faces_by_room.get(source.stem),
                )
                compartment_builds.append(room)
                manifest["components"]["compartments"].append({
                    "id": room.id, "source": str(source), "rules": room.rule_statistics,
                })
                print(f"舱室 {room.id} 完成，{len(room.faces)} 个面、{len(room.lines)} 段筋线。", flush=True)
            manifest.pop("active_compartment", None)

        reference_components = ()
        if reference := case.hull_inward_reference:
            manifest["stage"] = "build_hull_inward_reference"
            write_manifest(run_dir, manifest)
            wall_stations = {wall.attributes["station_id"] for wall in bulkheads
                             if reference.show_full_bands and wall.attributes["lower_panel_id"] is None}
            replaced_stations = tuple(station for station, _ in reference.stations if station in wall_stations)
            reference_components = build_hull_inward_reference(
                hull, reference, replaced_by_bulkheads=replaced_stations, frame_sides=frame_sides,
            )
            counts = Counter(component.attributes["station_id"] for component in reference_components
                             if component.kind == "hull_inward_contour")
            bands = {}
            for component in reference_components:
                if component.kind == "hull_inward_band":
                    attributes = component.attributes
                    bands[attributes["station_id"]] = {
                        key: attributes[key] for key in (
                            "band_area_mm2", "reserved_frame_area_mm2", "remaining_band_area_mm2",
                            "frame_ids", "piece_count",
                        )
                    }
            manifest["hull_inward_reference"] = {
                "offset_mm": reference.offset_mm,
                "mode": "full_bands" if reference.show_full_bands else "contours",
                "stations": [{"station_id": station, "x_mm": x, "contour_segments": counts[station],
                              **bands.get(station, {})}
                             for station, x in reference.stations if station not in replaced_stations],
                "replaced_by_bulkheads": replaced_stations,
                "sample_face_station_id": reference.sample_face_station_id,
            }
            if reference.show_full_bands:
                print(f"船壳内缩完成，{len(bands)} 档完整带面，{len(replaced_stations)} 档由舱壁替换。", flush=True)
            else:
                print(f"船壳内缩完成，{len(counts)} 档、{sum(counts.values())} 段轮廓线。", flush=True)

        markers = ()
        if overview:
            from .all_spacing import apply_panel_spacing
            from .profile_adjustment import adjust_profiles

            manifest["stage"] = "adjust_profiles"
            write_manifest(run_dir, manifest)
            room_count = len(compartment_builds)
            panel_traces = {}
            builds, adjusted_rooms, report, markers = adjust_profiles(
                builds, (*compartment_builds, *longitudinal_builds), frame_sides, beam_webs, tolerance,
                trim_events=edge_finisher.events, source=str(overview.profile_rules_source),
                watertight_bulkheads=bulkheads, compartment_sources=compartment_sources,
                longitudinal_bulkheads=longitudinal_walls,
                wall_bay_ids=overview.wall_bay_ids if case.compartment_rules else (),
                stations=dict(case.profile_stations), confirmed_rules=confirmed_rules,
                strong_frame_station_ids=case.strong_frame_station_ids,
                panel_traces=panel_traces,
                skip_opening_marker_ids=overview.skip_opening_marker_ids,
            )
            manifest["stage"] = "panel_spacing"
            builds, adjusted_rooms, bulkhead_stiffeners, manifest["panel_spacing"] = apply_panel_spacing(
                case, builds, adjusted_rooms, bulkheads, longitudinal_walls, bulkhead_stiffeners,
                manifest["components"].get("watertight_bulkhead_stiffeners", ()),
                panel_traces, report.get("wall_bay_adjustment", {}).get("walls", ()),
            )
            compartment_builds, longitudinal_builds = adjusted_rooms[:room_count], adjusted_rooms[room_count:]
            if "wall_bay_adjustment" in report:
                manifest["wall_bay_adjustment"] = report.pop("wall_bay_adjustment")
            manifest["profile_adjustment"] = report
            for record, room in zip(manifest["components"]["compartments"], compartment_builds, strict=True):
                record["rules"] = room.rule_statistics
            manifest["forward_compartment_clearance"] = edge_finisher.forward_endpoint_report(
                line for room in compartment_builds for line in room.lines
            )
        longitudinal_lines = []
        for wall in longitudinal_builds:
            for line in wall.lines:
                part = line_component(line, wall.id, line.host_face_id)
                longitudinal_lines.append(Component(part.id, "longitudinal_bulkhead_stiffener",
                                                    part.shape, part.attributes))
        registry = collect_components(
            builds, frame_sides, beam_webs, compartment_builds,
            (*bulkheads, *reference_components, *markers, *bulkhead_stiffeners, *longitudinal_walls,
             *longitudinal_lines),
        )
        _attach_geometry_indexes(manifest["components"], registry, builds, compartment_builds)
        if longitudinal_builds:
            indexes = {component.id: index for index, component in enumerate(registry)}
            manifest["components"]["longitudinal_bulkhead_stiffeners"] = [
                {"id": wall.id, "lines": [_line_record(line, indexes[line.id]) for line in wall.lines]}
                for wall in longitudinal_builds
            ]
        trimming_counts = Counter(event["kind"] for event in edge_finisher.events)
        manifest["edge_trimming"]["counts"] = dict(trimming_counts)
        if unresolved := trimming_counts["hull_edge_unresolved"]:
            print(f"船壳收边有 {unresolved} 段待确认，详见 manifest.json 的 edge_trimming。", flush=True)
        manifest["component_registry"] = [
            {"id": component.id, "kind": component.kind, "geometry_index": index,
             "attributes": component.attributes}
            for index, component in enumerate(registry)
        ]
        manifest["stage"] = "export_preview"
        write_manifest(run_dir, manifest)
        if overview:
            manifest["iges_readback"] = export_review_iges(registry, run_dir, tolerance, allow_partial=case.allow_partial_iges)
            manifest["preview"] = manifest["iges_readback"]["file"]
        else:
            manifest["iges_readback"] = export_preview(
                tuple(builds), run_dir, tolerance, tuple(frame_sides), tuple(beam_webs),
                tuple(compartment_builds), registry, reference_components=reference_components,
            )
            manifest["preview"] = "preview.igs"
        manifest["stage"] = "complete"
        manifest["status"] = ("preview_with_warnings" if manifest["iges_readback"].get("status") == "warnings"
                              else "complete")
        write_manifest(run_dir, manifest)
    except Exception as error:
        manifest["status"] = "failed"
        manifest["error"] = str(error)
        write_manifest(run_dir, manifest)
        raise RuntimeError(f"阶段 {manifest['stage']} 失败。运行记录 {run_dir}") from error
    return run_dir
