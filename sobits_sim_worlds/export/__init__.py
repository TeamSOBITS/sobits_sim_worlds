"""Post-processing of exported simulator formats, and settings shared by every export."""

# sdf2mjcf --max-hull-vertices for every world, model and on-demand MJCF (PhysX's default hull limit). MuJoCo gets
# mesh-mesh contacts wrong on hulls with hundreds of vertices: a book rested 10 mm inside the rcw2026_arena laundry
# desk (302-vertex top hull), and 64 puts it on the top (ADR 0005).
MJCF_MAX_HULL_VERTICES = 64
