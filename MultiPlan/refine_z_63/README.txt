X62 make_x_pipeline modified code package

Modified files:

1. S0/refine_x62/get_x_edgesv2.py
   Used by make_x_face_pipeline step2.
   Main change: hull X-section extraction now discretizes section curves,
   snaps nearby endpoints, filters the selected Y-side hull half, and keeps
   the outer connected section component before writing 3_edges_*.igs.

2. S0/refine_x62/extract_facesv2.py
   Used by make_x_face_pipeline step4.
   Main change: X face construction now infers step-chain terminal points,
   splits hull contour edges at extension intersections, and closes the face
   through graph search along the hull contour.

Verified cases on the provided hull shell:

- X=320250: step2 and step4 succeeded.
- X=335350: step2 and step4 succeeded.

Usage:

Copy the S0/refine_x62 directory in this package over the same path in the
target project.
