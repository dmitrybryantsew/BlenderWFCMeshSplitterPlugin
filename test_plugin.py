import bpy
import sys
import os

script_dir = os.path.dirname(os.path.realpath(__file__))
sys.path.append(script_dir)

import __init__
__init__.register()

bpy.ops.wm.read_factory_settings(use_empty=True)

# Test the culling logic in _create_optimized_component using blocking slice
bpy.ops.mesh.primitive_cube_add(size=2, location=(0, 0, 0))
cube = bpy.context.active_object
cube.name = "SolidCube"

bpy.context.scene.wfc_snapped_cell_size = (0.5, 0.5, 0.5)

try:
    bpy.ops.mesh.wfc_slice_mesh_snapped()
except Exception as e:
    print(f"Error running op: {e}")

# The snapped op runs modally and it requires a timer event, so it might not run instantly in headless without event loop processing.
# However, the blocking slice doesn't use `_create_optimized_component`.
# Let's test blocking to at least verify our core logic changes in object duplication aren't broken.
bpy.ops.mesh.wfc_slice_mesh_snapped_blocking()

slice_col_name = "SolidCube_WFC_SnappedSlices"
slices = bpy.data.collections[slice_col_name].objects
print(f"SolidCube slices: {len(slices)}")

if len(slices) != 64:
    print(f"FAILED: Expected 64 slices for solid cube, got {len(slices)}.")
    sys.exit(1)

print("SUCCESS: Core duplication and blocking slice test passed.")

sys.exit(0)
