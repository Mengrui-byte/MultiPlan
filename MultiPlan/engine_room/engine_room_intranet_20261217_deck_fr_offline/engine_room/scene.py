"""Flatten the shared construct results into one ordered component registry."""

from dataclasses import asdict

from jicang.fine1010 import get_edge_points

from .model import Component


def line_component(line, owner_id, host_face_id):
    attributes = {
        "owner_id": owner_id, "host_face_id": line.host_face_id or host_face_id,
        "endpoints_mm": sorted(point.Coord() for point in get_edge_points(line.edge)),
    }
    if line.candidate is not None:
        attributes["candidate"] = asdict(line.candidate)
    return Component(line.id, line.kind, line.edge, attributes)


def collect_components(decks, frame_sides=(), beam_webs=(), compartments=(), reference_components=()):
    components = []
    for deck in decks:
        panel_id = deck.case.panel_id
        owner_id = deck.case.parent_panel_id or panel_id
        components.append(Component(panel_id, "deck_panel", deck.face, {
            "owner_id": owner_id, "z_mm": deck.case.z_mm, "z_end_mm": deck.case.z_end_mm,
            "camber_yz_mm": deck.case.camber_yz_mm,
            "opening_ids": [opening.id for opening in deck.openings],
            "confirmed_longitudinal_extent_mm": deck.case.confirmed_longitudinal_extent_mm,
        }))
        components.extend(line_component(line, owner_id, panel_id) for line in deck.lines)
    for side in frame_sides:
        components.append(Component(side.id, "transverse_frame", side.face, {
            "parameters": asdict(side.case), "side": side.side,
            "lower_contact_mm": side.lower_contact_mm, "upper_contact_mm": side.upper_contact_mm,
        }))
    for web in beam_webs:
        components.append(Component(web.case.id, "longitudinal_beam_web", web.face, {
            "parameters": asdict(web.case), "frame_side_id": web.frame_side.id,
            "deck_contact_mm": web.deck_contact_mm, "frame_contact_mm": web.frame_contact_mm,
        }))
    for room in compartments:
        for piece in room.faces:
            components.append(Component(piece.id, "compartment_surface", piece.face, {
                "owner_id": room.id, "source": str(room.source),
                "source_face_index": piece.source_index, "source_face_id": piece.source_id,
            }))
        components.extend(line_component(line, room.id, line.host_face_id) for line in room.lines)
    components.extend(reference_components)
    ids = [component.id for component in components]
    if len(set(ids)) != len(ids):
        raise ValueError("合成构件 ID 重复，请核对甲板、舱室和局部构件配置。")
    return tuple(components)
