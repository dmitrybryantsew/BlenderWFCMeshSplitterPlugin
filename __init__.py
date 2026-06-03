import math

bl_info = {
    "name": "WFC Mesh Slicer",
    "blender": (4, 0, 0),
    "category": "Mesh",
    "version": (1, 1, 0),
    "author": "Your Name",
    "description": "Slice 3D models into separate components using cube boundaries for Wave Function Collapse",
    "location": "View3D > Sidebar > WFC Tab",
}

import bpy
import bmesh
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
from bpy.types import Operator, Panel, PropertyGroup
from bpy.props import IntProperty, FloatProperty, BoolProperty, EnumProperty, FloatVectorProperty, StringProperty # ADD THIS!
import json

def print_progress(processed_count, total_count, ix, iy, iz):
    """Prints progress to the Blender System Console."""
    if total_count > 0:
        percent_complete = (processed_count / total_count) * 100
        # Using \r to overwrite the previous line in the console (works in some terminals)
        # Blender's console might not fully support \r as well as a standard terminal.
        # os.system('cls') or os.system('clear') are too heavy.
        # For Blender, simple print is often best.
        print(f"Processing: {processed_count}/{total_count} ({percent_complete:.2f}%) - Current Cell: [{ix},{iy},{iz}]")
    else:
        print(f"Processing cell [{ix},{iy},{iz}] (Total not yet finalized or zero)")


# <<< START OF NEW SOLIDIFICATION FUNCTIONS >>>
# These functions are based on the Claude code you provided, with necessary adjustments.

def _solidify_remove_duplicate_faces(bm):
    """Remove faces that are exactly on top of each other, helper for solidification."""
    removed_count = 0
    faces_to_remove = []
    face_groups = {}

    if not bm.faces:  # Handle empty bmesh
        return 0

    bm.faces.ensure_lookup_table()  # Ensure valid before iteration

    for face in bm.faces:
        if not face.is_valid: continue  # Skip if already invalidated
        center = face.calc_center_median()
        normal = face.normal
        key = (
            round(center.x, 6), round(center.y, 6), round(center.z, 6),
            round(normal.x, 6), round(normal.y, 6), round(normal.z, 6)
        )
        if key not in face_groups:
            face_groups[key] = []
        face_groups[key].append(face)

    for group in face_groups.values():
        if len(group) > 1:
            # Keep the first face, mark others for removal
            for face_to_remove_candidate in group[1:]:
                if face_to_remove_candidate.is_valid:  # Double check validity
                    faces_to_remove.append(face_to_remove_candidate)

    unique_faces_to_remove = list(set(faces_to_remove))  # Remove potential duplicates from the list itself

    for face_obj in unique_faces_to_remove:
        if face_obj.is_valid:
            try:
                bm.faces.remove(face_obj)
                removed_count += 1
            except Exception as e:
                print(f"Warning: Could not remove duplicate face: {e}")

    if removed_count > 0:
        bm.faces.ensure_lookup_table()
    return removed_count


def _solidify_is_face_internal(face, bvh, obj_diagonal, epsilon_offset=0.001, max_dist_factor_from_epsilon=20.0):
    """
    Conservatively check if a face is internal.
    A face is primarily considered internal if rays cast ALONG its normal AND OPPOSITE its normal
    BOTH hit other geometry relatively close, and those hits are on surfaces facing towards the ray origin.

    obj_diagonal: The diagonal of the object's bounding box, for context.
    epsilon_offset: Small offset to start rays to avoid self-intersection.
    max_dist_factor_from_epsilon: How many times epsilon_offset a hit can be to be considered "close".
    """
    if not face.is_valid or not face.normal.length > 0.5:  # Check for valid normal
        return False

    face_center = face.calc_center_median()
    face_normal = face.normal.normalized()

    # Define "close hit distance": should be small relative to epsilon_offset
    # For example, if epsilon is 0.001, a close hit might be within 0.02 (0.001 * 20)
    close_hit_max_dist = epsilon_offset * max_dist_factor_from_epsilon
    # As a sanity check, cap this close distance to a small fraction of the object's size too
    close_hit_max_dist = min(close_hit_max_dist, obj_diagonal * 0.05)  # Max 5% of object diagonal for "close"
    # Ensure it's at least a bit more than epsilon itself
    close_hit_min_dist = epsilon_offset * 1.5

    hits_both_sides_close_and_facing = 0

    # --- Check 1: Ray along face normal (outward) ---
    ray_dir_out = face_normal
    ray_start_out = face_center + ray_dir_out * epsilon_offset

    # We need a reasonable max distance for the ray cast itself, related to object size
    # This prevents rays from going "to infinity" if the mesh is open.
    effective_ray_max_dist = obj_diagonal * 2.0

    hit_loc, hit_normal_geom, hit_idx, hit_dist = bvh.ray_cast(
        ray_start_out, ray_dir_out, effective_ray_max_dist
    )

    if hit_loc and close_hit_min_dist < hit_dist < close_hit_max_dist:
        # Check if the hit geometry normal is pointing against the ray direction
        # (i.e., we hit the "inside" surface of an enclosing shell)
        if hit_normal_geom.dot(ray_dir_out) < -0.5:  # Dot product < 0 means normals are opposed more than 90 deg
            hits_both_sides_close_and_facing += 1
            # print(f"DEBUG face {face.index}: OUTWARD close hit at {hit_dist:.4f} (thresh {close_hit_max_dist:.4f}), dot {hit_normal_geom.dot(ray_dir_out):.2f}")

    # --- Check 2: Ray opposite face normal (inward) ---
    ray_dir_in = -face_normal
    ray_start_in = face_center + ray_dir_in * epsilon_offset  # Offset along this new ray dir

    hit_loc, hit_normal_geom, hit_idx, hit_dist = bvh.ray_cast(
        ray_start_in, ray_dir_in, effective_ray_max_dist
    )

    if hit_loc and close_hit_min_dist < hit_dist < close_hit_max_dist:
        if hit_normal_geom.dot(ray_dir_in) < -0.5:
            hits_both_sides_close_and_facing += 1
            # print(f"DEBUG face {face.index}: INWARD close hit at {hit_dist:.4f} (thresh {close_hit_max_dist:.4f}), dot {hit_normal_geom.dot(ray_dir_in):.2f}")

    # Only if BOTH sides had a qualifying close hit, consider it internal.
    is_internal = (hits_both_sides_close_and_facing == 2)
    # if is_internal:
    #     print(f"DEBUG face {face.index}: MARKED INTERNAL by dual close hit.")
    # elif hits_both_sides_close_and_facing == 1:
    #     print(f"DEBUG face {face.index}: Only one side hit qualifying. NOT marked.")

    return is_internal


def _solidify_remove_internal_faces(bm, context, bvh_build_epsilon=1e-5, ray_dist_factor_from_epsilon=20.0):
    """
    Remove faces that are internal using BVH ray casting.
    This version is more conservative.
    ray_dist_factor_from_epsilon: Multiplier for epsilon_offset to define "close" hit.
    """
    removed_count = 0

    if not bm.faces:
        print("BMesh Raycast: BMesh has no faces.")
        return 0

    bm.normal_update()
    bm.faces.ensure_lookup_table()
    initial_bm_face_count = len(bm.faces)
    print(f"BMesh Raycast: Starting with {initial_bm_face_count} faces for ray casting.")

    # --- Calculate object bounding box diagonal for scaling ray distances ---
    obj_min_co = Vector((float('inf'), float('inf'), float('inf')))
    obj_max_co = Vector((float('-inf'), float('-inf'), float('-inf')))
    if bm.verts:
        for v in bm.verts:  # Iterate over BMesh vertices directly
            v_co = v.co
            obj_min_co.x = min(obj_min_co.x, v_co.x)
            obj_min_co.y = min(obj_min_co.y, v_co.y)
            obj_min_co.z = min(obj_min_co.z, v_co.z)
            obj_max_co.x = max(obj_max_co.x, v_co.x)
            obj_max_co.y = max(obj_max_co.y, v_co.y)
            obj_max_co.z = max(obj_max_co.z, v_co.z)

        obj_diagonal = (obj_max_co - obj_min_co).length
        if obj_diagonal < 1e-5:  # Handle zero-size or very tiny bounding box
            obj_diagonal = 1.0  # Default scale to prevent issues
            print(f"BMesh Raycast: Object diagonal very small, using default scale of 1.0")
    else:
        obj_diagonal = 1.0  # Default if no verts
        print(f"BMesh Raycast: No vertices in BMesh, using default diagonal scale of 1.0")
    print(f"BMesh Raycast: Object diagonal for scaling: {obj_diagonal:.4f}")
    # --- End BBox Calc ---

    faces_to_remove_via_raycast = []
    bvh = None

    # Create a snapshot mesh data-block for BVH tree construction
    temp_mesh_bvh = bpy.data.meshes.new(".temp_bvh_raycast_solidify")
    bm.to_mesh(temp_mesh_bvh)  # Current state of bm
    temp_mesh_bvh.update()

    if not temp_mesh_bvh.vertices or not temp_mesh_bvh.polygons:
        print("BMesh Raycast: Temporary mesh for BVH is empty. Skipping.")
        bpy.data.meshes.remove(temp_mesh_bvh)
        return 0

    try:
        verts_co = [v.co.copy() for v in temp_mesh_bvh.vertices]
        polys_idx = [p.vertices[:] for p in temp_mesh_bvh.polygons]
        bvh = BVHTree.FromPolygons(verts_co, polys_idx, epsilon=bvh_build_epsilon)
    except Exception as e:
        print(f"BMesh Raycast: Error building BVH tree: {e}")
        bpy.data.meshes.remove(temp_mesh_bvh)
        return 0

    # Iterate over the bmesh (bm) faces and check against the BVH
    for face in bm.faces:
        if not face.is_valid: continue
        if _solidify_is_face_internal(face, bvh, obj_diagonal, epsilon_offset=0.001,
                                      max_dist_factor_from_epsilon=ray_dist_factor_from_epsilon):
            faces_to_remove_via_raycast.append(face)

    bpy.data.meshes.remove(temp_mesh_bvh)

    print(f"BMesh Raycast: Marked {len(faces_to_remove_via_raycast)} faces for removal.")

    if faces_to_remove_via_raycast:
        for face_to_remove in faces_to_remove_via_raycast:
            if face_to_remove.is_valid:
                try:
                    bm.faces.remove(face_to_remove)
                    removed_count += 1
                except ValueError:
                    pass  # Already removed or invalid

    if removed_count > 0:
        print(f"BMesh Raycast: Successfully removed {removed_count} faces.")
        bm.faces.ensure_lookup_table()
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        # A light merge might be good here if many internal faces were removed
        try:
            bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.00001)
        except:
            pass  # Non-critical

    return removed_count

def _solidify_fill_holes(bm):
    """Fill any holes that might have been created, helper for solidification."""
    if not bm.edges: return  # Handle empty bmesh

    # More direct way to get boundary edges in bmesh
    boundary_edges = [edge for edge in bm.edges if edge.is_boundary]

    if boundary_edges:
        print(f"Attempting to fill holes using {len(boundary_edges)} boundary edges.")
        try:
            bmesh.ops.holes_fill(bm, edges=boundary_edges)
            bm.faces.ensure_lookup_table()  # Update after adding faces
            print("Hole filling operation completed.")
        except Exception as e:
            print(f"Error during hole filling: {e}")
    else:
        print("No boundary edges found to fill for solidification.")



def solidify_joined_mesh(obj_to_solidify, context):
    """
    Main function to remove internal faces and create a solid mesh.
    Assumes obj_to_solidify is the target mesh object.
    """
    if obj_to_solidify is None or obj_to_solidify.type != 'MESH':
        print("Solidify Error: Invalid object passed or not a MESH.")
        return False

    current_active = context.view_layer.objects.active
    current_mode = 'OBJECT'
    if current_active and hasattr(current_active, 'mode'):
        current_mode = current_active.mode

    # Ensure object mode and correct active object for operations
    if obj_to_solidify.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')
    context.view_layer.objects.active = obj_to_solidify

    mesh_data = obj_to_solidify.data
    bm = bmesh.new()
    bm.from_mesh(mesh_data)

    # Method 1: Remove duplicate faces
    removed_duplicates = _solidify_remove_duplicate_faces(bm)

    # Method 2: Remove internal faces - FIXED PARAMETER ORDER
    removed_internal = _solidify_remove_internal_faces(bm, context)

    # Method 3: Fill holes if any were created
    _solidify_fill_holes(bm)

    # Update mesh from bmesh
    bm.to_mesh(mesh_data)
    bm.free()
    mesh_data.update()  # Ensure changes are reflected visually and internally

    print(
        f"Solidification of '{obj_to_solidify.name}' complete: {removed_duplicates} duplicate faces, {removed_internal} internal faces removed.")

    # Restore original context if possible
    if current_active and current_active.name in bpy.data.objects:  # Check if still exists
        context.view_layer.objects.active = current_active
        if current_active.mode != current_mode:
            try:
                bpy.ops.object.mode_set(mode=current_mode)
            except RuntimeError:
                pass  # Object might not support original mode anymore
    elif bpy.data.objects:  # Fallback if original active is gone
        context.view_layer.objects.active = bpy.data.objects[0]

    return True


# <<< END OF NEW SOLIDIFICATION FUNCTIONS >>>

class WFC_OT_slice_mesh(Operator):
    """Slice selected mesh into separate components using cube boundaries"""
    bl_idname = "mesh.wfc_slice_mesh"
    bl_label = "Slice Mesh with Cubes"
    bl_options = {'REGISTER', 'UNDO'}

    grid_resolution: IntProperty(
        name="Grid Resolution",
        description="Number of cubes per axis",
        default=10,
        min=2,
        max=50
    )

    slice_method: EnumProperty(
        name="Slice Method",
        description="How to slice the mesh",
        items=[
            ('INTERSECT', "Intersect", "Extract mesh parts that intersect with each cube"),
            ('BISECT', "Bisect", "Use planes to cut mesh into grid sections"),
            ('BOOLEAN', "Boolean", "Use boolean operations with cube volumes")
        ],
        default='INTERSECT'
    )

    create_guide_cubes: BoolProperty(
        name="Create Guide Cubes",
        description="Create visual guide cubes to show slice boundaries",
        default=True
    )

    min_vertex_threshold: IntProperty(
        name="Min Vertices",
        description="Minimum vertices required for a component to be kept",
        default=10,  # Adjusted from 3, as boolean cleanup already checks for 3
        min=1,
        max=1000
    )

    cleanup_components: BoolProperty(
        name="Cleanup Small Components",
        description="Remove components with fewer vertices than threshold",
        default=True
    )

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'

    def execute(self, context):
        obj = context.active_object

        if not obj or obj.type != 'MESH':
            self.report({'ERROR'}, "Please select a mesh object")
            return {'CANCELLED'}

        print(f"Processing object: {obj.name}")

        # Get object bounds in world space
        # Ensure the object's matrix_world is up-to-date if it has been transformed non-uniformly
        bpy.context.view_layer.update()  # Important for accurate bounds if object transformed
        bbox_corners = [obj.matrix_world @ Vector(corner) for corner in obj.bound_box]
        min_coord = Vector(
            (min(v.x for v in bbox_corners), min(v.y for v in bbox_corners), min(v.z for v in bbox_corners)))
        max_coord = Vector(
            (max(v.x for v in bbox_corners), max(v.y for v in bbox_corners), max(v.z for v in bbox_corners)))

        # Calculate grid dimensions
        dimensions = max_coord - min_coord
        if dimensions.x == 0 or dimensions.y == 0 or dimensions.z == 0:
            self.report({'ERROR'}, "Object has zero dimension on an axis. Cannot slice.")
            return {'CANCELLED'}

        step = Vector((
            dimensions.x / self.grid_resolution,
            dimensions.y / self.grid_resolution,
            dimensions.z / self.grid_resolution
        ))

        # Create collections
        slice_collection_name = f"{obj.name}_WFC_Slices"
        guide_collection_name = f"{obj.name}_WFC_Guides"

        # Remove existing collections if they exist
        for coll_name in [slice_collection_name, guide_collection_name]:
            if coll_name in bpy.data.collections:
                existing_coll = bpy.data.collections[coll_name]
                # Remove objects from collection first
                for ob_in_coll in list(existing_coll.objects):  # list() to avoid issues while modifying
                    bpy.data.objects.remove(ob_in_coll, do_unlink=True)
                bpy.data.collections.remove(existing_coll)

        slice_collection = bpy.data.collections.new(slice_collection_name)
        context.scene.collection.children.link(slice_collection)

        guide_collection = None  # Initialize
        if self.create_guide_cubes:
            guide_collection = bpy.data.collections.new(guide_collection_name)
            context.scene.collection.children.link(guide_collection)

        component_count = 0
        # Process based on slice method
        if self.slice_method == 'BISECT':
            component_count = self.slice_with_bisect(context, obj, min_coord, step, slice_collection, guide_collection)
        elif self.slice_method == 'BOOLEAN':
            component_count = self.slice_with_boolean(context, obj, min_coord, step, slice_collection, guide_collection)
        else:  # INTERSECT (Often implies boolean as well for precise cutting)
            component_count = self.slice_with_intersect(context, obj, min_coord, step, slice_collection,
                                                        guide_collection)

        print(f"Created {component_count} mesh components")
        self.report({'INFO'}, f"Created {component_count} mesh components for WFC")
        return {'FINISHED'}

    def slice_with_intersect(self, context, obj, min_coord, step, slice_collection, guide_collection):
        """Slice mesh by extracting parts that intersect with cube volumes (using boolean)"""
        component_count = 0
        original_active = context.view_layer.objects.active
        original_mode = context.mode

        # Ensure we are in Object mode before starting
        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        for x in range(self.grid_resolution):
            for y in range(self.grid_resolution):
                for z in range(self.grid_resolution):
                    cube_min = min_coord + Vector((x * step.x, y * step.y, z * step.z))
                    cube_max = cube_min + step
                    cube_center = (cube_min + cube_max) * 0.5

                    if self.create_guide_cubes and guide_collection:
                        self.create_guide_cube(cube_min, cube_max, x, y, z, guide_collection)

                    # For 'INTERSECT' method, we usually still use boolean to get the precise cut
                    component = self.create_cube_component_boolean(context, obj, cube_center, step, x, y, z,
                                                                   slice_collection)
                    if component:
                        component_count += 1

        # Restore original selection and mode
        context.view_layer.objects.active = original_active
        if context.mode != original_mode:
            bpy.ops.object.mode_set(mode=original_mode)
        return component_count

    def slice_with_bisect(self, context, obj, min_coord, step, slice_collection, guide_collection):
        """Slice mesh using bisect operations along grid planes"""
        component_count = 0
        original_active = context.view_layer.objects.active
        original_mode = context.mode

        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        # Create working copy of the mesh object to operate on
        # This avoids modifying the original object directly with bisect
        bpy.ops.object.select_all(action='DESELECT')
        obj.select_set(True)
        context.view_layer.objects.active = obj
        bpy.ops.object.duplicate_move(OBJECT_OT_duplicate={"linked": False, "mode": 'TRANSLATION'})
        temp_obj = context.active_object
        temp_obj.name = f"{obj.name}_bisect_temp"

        # Link to scene, but not to the final slice_collection yet
        if temp_obj.name not in context.scene.collection.objects:
            context.scene.collection.objects.link(temp_obj)

        context.view_layer.objects.active = temp_obj
        bpy.ops.object.mode_set(mode='EDIT')

        bm = bmesh.from_edit_mesh(temp_obj.data)

        # Bisect along each axis to create grid
        # Need to transform plane_co to local space of temp_obj
        inv_matrix = temp_obj.matrix_world.inverted()

        for axis_idx in range(3):  # X, Y, Z
            for i in range(1, self.grid_resolution):
                plane_co_world = min_coord.copy()
                plane_co_world[axis_idx] += i * step[axis_idx]

                plane_co_local = inv_matrix @ plane_co_world

                plane_no_world = Vector((0, 0, 0))
                plane_no_world[axis_idx] = 1.0
                plane_no_local = inv_matrix.to_3x3() @ plane_no_world
                plane_no_local.normalize()

                bmesh.ops.bisect_plane(
                    bm,
                    geom=bm.verts[:] + bm.edges[:] + bm.faces[:],
                    plane_co=plane_co_local,
                    plane_no=plane_no_local,
                    clear_inner=False,  # We want to keep both sides to separate later
                    clear_outer=False
                )
                bm.verts.ensure_lookup_table()  # Re-index after bisection
                bm.faces.ensure_lookup_table()

        bmesh.update_edit_mesh(temp_obj.data)  # Write changes back before separating
        bpy.ops.object.mode_set(mode='OBJECT')  # Go to object mode to use separate

        context.view_layer.objects.active = temp_obj
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        bpy.ops.mesh.separate(type='LOOSE')  # Separate into new objects
        bpy.ops.object.mode_set(mode='OBJECT')

        # Selected objects are now the separated parts
        separated_parts = list(context.selected_objects)  # Make a copy

        if temp_obj in separated_parts:  # Remove the original temp object if it's empty or just one part
            separated_parts.remove(temp_obj)
            bpy.data.objects.remove(temp_obj, do_unlink=True)  # remove it entirely
        else:  # if temp_obj wasn't selected, it means it was fully separated. Delete it.
            bpy.data.objects.remove(temp_obj, do_unlink=True)

        idx = 0
        for part in separated_parts:
            if part.type == 'MESH' and len(part.data.vertices) >= self.min_vertex_threshold:
                part.name = f"WFC_Component_Bisect_{idx}"
                part["wfc_component_id"] = idx  # Add custom property
                # Move to correct collection
                if part.name in context.scene.collection.objects:  # Check if it's in main scene collection
                    context.scene.collection.objects.unlink(part)
                if part.name not in slice_collection.objects:
                    slice_collection.objects.link(part)
                component_count += 1
                idx += 1
            else:  # Cleanup small or non-mesh parts
                bpy.data.objects.remove(part, do_unlink=True)

        # Restore original selection and mode
        context.view_layer.objects.active = original_active
        if context.mode != original_mode:
            bpy.ops.object.mode_set(mode=original_mode)
        return component_count

    def slice_with_boolean(self, context, obj, min_coord, step, slice_collection, guide_collection):
        """Slice mesh using boolean operations with cube volumes"""
        # This is essentially the same as slice_with_intersect for this implementation
        return self.slice_with_intersect(context, obj, min_coord, step, slice_collection, guide_collection)

    def cube_intersects_mesh(self, context, obj, bm, cube_min_world, cube_max_world):
        """Basic AABB intersection test in world space, then local for more precision if needed."""
        # Quick AABB check in world space
        obj_bbox_corners = [obj.matrix_world @ Vector(corner) for corner in obj.bound_box]
        obj_min_world = Vector((min(v.x for v in obj_bbox_corners), min(v.y for v in obj_bbox_corners),
                                min(v.z for v in obj_bbox_corners)))
        obj_max_world = Vector((max(v.x for v in obj_bbox_corners), max(v.y for v in obj_bbox_corners),
                                max(v.z for v in obj_bbox_corners)))

        # Check if cube AABB and object AABB overlap
        overlap_x = obj_min_world.x <= cube_max_world.x and obj_max_world.x >= cube_min_world.x
        overlap_y = obj_min_world.y <= cube_max_world.y and obj_max_world.y >= cube_min_world.y
        overlap_z = obj_min_world.z <= cube_max_world.z and obj_max_world.z >= cube_min_world.z

        if not (overlap_x and overlap_y and overlap_z):
            return False  # No AABB overlap, definitely no intersection

        # More precise check (e.g. if any part of the mesh is within the cube)
        # This is implicitly handled by the boolean operation in create_cube_component_boolean
        # For now, we rely on the boolean to give an empty result if no true intersection.
        return True

    def create_cube_component_boolean(self, context, obj, cube_center_world, cube_step_world, x, y, z, collection):
        original_active = context.view_layer.objects.active
        original_mode = context.mode

        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        bool_cube = None
        temp_obj = None  # This will be the duplicated original, then the boolean result
        mesh_copy_data = None  # Data of the duplicated original
        component_created_successfully = False  # Flag

        print(f"\n--- Processing cell {x},{y},{z} ---")
        print(f"Cube Center: {cube_center_world}, Cube Step: {cube_step_world}")

        try:
            # Create boolean cube
            bpy.ops.mesh.primitive_cube_add(location=cube_center_world, scale=(1, 1, 1))
            bool_cube = context.active_object
            bool_cube.name = f"DEBUG_BoolCube_{x}_{y}_{z}"
            bool_cube.scale = cube_step_world * 0.5
            print(f"Created DEBUG_BoolCube: {bool_cube.name} at {bool_cube.location} with scale {bool_cube.scale}")

            # Duplicate original mesh for the boolean operation
            bpy.ops.object.select_all(action='DESELECT')
            obj.select_set(True)
            context.view_layer.objects.active = obj
            bpy.ops.object.duplicate_move(OBJECT_OT_duplicate={"linked": False, "mode": 'TRANSLATION'})
            temp_obj = context.active_object  # This is now the duplicated original
            temp_obj.name = f"DEBUG_TempSliceInput_{x}_{y}_{z}"
            mesh_copy_data = temp_obj.data
            print(f"Duplicated input to: {temp_obj.name}")

            if temp_obj.name not in context.scene.collection.objects:
                context.scene.collection.objects.link(temp_obj)

            # Apply boolean modifier
            context.view_layer.objects.active = temp_obj
            bool_mod = temp_obj.modifiers.new(name="WFCSliceBoolean", type='BOOLEAN')
            bool_mod.operation = 'INTERSECT'
            bool_mod.object = bool_cube
            bool_mod.solver = 'EXACT'  # Try 'FAST' if 'EXACT' causes issues
            print(f"Applying Boolean INTERSECT with {bool_cube.name} to {temp_obj.name}")

            bpy.ops.object.modifier_apply(modifier="WFCSliceBoolean")
            print(f"Boolean applied. Vertices in {temp_obj.name} (now result): {len(temp_obj.data.vertices)}")
            temp_obj.name = f"DEBUG_TempSliceResult_{x}_{y}_{z}"  # Rename to indicate it's the result

            if len(temp_obj.data.vertices) >= self.min_vertex_threshold:
                context.view_layer.objects.active = temp_obj
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.mesh.select_all(action='SELECT')
                bpy.ops.mesh.remove_doubles(threshold=0.0001)
                bpy.ops.object.mode_set(mode='OBJECT')
                print(f"After remove_doubles, Vertices: {len(temp_obj.data.vertices)}")

                if len(temp_obj.data.vertices) >= self.min_vertex_threshold:
                    temp_obj.name = f"WFC_Component_{x}_{y}_{z}"
                    temp_obj["wfc_grid_x"] = x
                    temp_obj["wfc_grid_y"] = y
                    temp_obj["wfc_grid_z"] = z

                    if temp_obj.name in context.scene.collection.objects:
                        context.scene.collection.objects.unlink(temp_obj)
                    if temp_obj.name not in collection.objects:
                        collection.objects.link(temp_obj)

                    # Only remove bool_cube if successful here
                    bpy.data.objects.remove(bool_cube, do_unlink=True)
                    bool_cube = None
                    component_created_successfully = True  # Mark success

                    context.view_layer.objects.active = original_active
                    if context.mode != original_mode:
                        bpy.ops.object.mode_set(mode=original_mode)
                    return temp_obj  # Return the successfully created component

            # If not enough vertices or other failure path within the try block
            if not component_created_successfully:
                print(
                    f"Component for {x},{y},{z} failed: Not enough vertices ({len(temp_obj.data.vertices)}) or other issue.")
                # Don't delete temp_obj or bool_cube yet for inspection

        except RuntimeError as e:
            print(f"Runtime error creating boolean component at {x},{y},{z}: {e}")
            # Don't delete temp_obj or bool_cube for inspection
        except Exception as e:
            print(f"General error creating boolean component at {x},{y},{z}: {e}")
            # Don't delete temp_obj or bool_cube for inspection
        finally:
            # Conditional cleanup based on success
            if component_created_successfully:
                # bool_cube was already removed if successful
                pass
            else:
                # If failed, bool_cube and temp_obj (if they exist) are kept for debugging
                print(f"--- Cell {x},{y},{z} FAILED. Keeping DEBUG objects. ---")
                if bool_cube:
                    bool_cube.display_type = 'WIRE'  # Make it easy to see
                    bool_cube.hide_select = False
                if temp_obj:  # temp_obj is the result of the boolean here
                    temp_obj.hide_select = False

            context.view_layer.objects.active = original_active
            if context.mode != original_mode:
                bpy.ops.object.mode_set(mode=original_mode)

        return None  # Return None if component creation failed

    def create_guide_cube(self, cube_min_world, cube_max_world, x, y, z, guide_collection_ref):
        """Create a visual guide cube to show slice boundaries"""
        if not guide_collection_ref:  # Check if guide_collection was actually created
            return

        cube_center_world = (cube_min_world + cube_max_world) * 0.5
        cube_dimensions_world = cube_max_world - cube_min_world

        bpy.ops.mesh.primitive_cube_add(location=cube_center_world, scale=(1, 1, 1))
        guide_obj = bpy.context.active_object
        guide_obj.name = f"Guide_Cube_{x}_{y}_{z}"

        # Scale the guide cube to match the cell dimensions
        guide_obj.scale = cube_dimensions_world * 0.5

        guide_obj.display_type = 'WIRE'  # Show as wireframe
        guide_obj.hide_render = True  # Don't render guide cubes

        # Move to guide collection
        if guide_obj.name in bpy.context.scene.collection.objects:
            bpy.context.scene.collection.objects.unlink(guide_obj)
        if guide_obj.name not in guide_collection_ref.objects:
            guide_collection_ref.objects.link(guide_obj)

    def create_mesh_component(self, context, original_obj, verts_in_cube_indices, x, y, z, collection):
        """Create a new mesh component from selected vertices of original_obj.data"""
        # This method is more complex if trying to perfectly extract from original mesh data
        # Using boolean or bisection methods are generally more robust for creating new objects
        # For now, this method is not directly used by the main slice methods
        # but kept for potential future use or different strategies.
        if not verts_in_cube_indices:
            return None

        # Ensure we are in object mode
        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        # Create a new mesh and object
        new_mesh_data = bpy.data.meshes.new(f"WFC_Component_Manual_{x}_{y}_{z}")
        new_obj = bpy.data.objects.new(new_mesh_data.name, new_mesh_data)
        collection.objects.link(new_obj)
        context.view_layer.objects.active = new_obj

        # Use bmesh to build the new mesh
        bm = bmesh.new()

        # Create a mapping from old vertex index to new bmesh vertex
        old_to_new_bmesh_verts = {}

        original_mesh_data = original_obj.data

        # Add only the relevant vertices
        for v_idx in verts_in_cube_indices:
            old_vert = original_mesh_data.vertices[v_idx]
            new_bmesh_vert = bm.verts.new(old_vert.co)  # Use original coords
            old_to_new_bmesh_verts[v_idx] = new_bmesh_vert

        bm.verts.ensure_lookup_table()  # Important after adding verts

        # Add faces if all their vertices are in our selected set
        for old_poly in original_mesh_data.polygons:
            poly_verts_in_selection = True
            bmesh_face_verts = []
            for v_idx in old_poly.vertices:
                if v_idx in old_to_new_bmesh_verts:
                    bmesh_face_verts.append(old_to_new_bmesh_verts[v_idx])
                else:
                    poly_verts_in_selection = False
                    break

            if poly_verts_in_selection and len(bmesh_face_verts) >= 3:
                try:
                    bm.faces.new(bmesh_face_verts)
                except ValueError:  # e.g. verts not unique, or collinear
                    print(
                        f"Could not create face for component {x},{y},{z} from verts: {[v.index for v in bmesh_face_verts]}")
                    pass

        bm.faces.ensure_lookup_table()  # Important after adding faces

        if not bm.faces:  # If no faces were created, it's not a valid mesh part
            bm.free()
            bpy.data.objects.remove(new_obj, do_unlink=True)
            bpy.data.meshes.remove(new_mesh_data)
            return None

        bm.to_mesh(new_mesh_data)
        bm.free()
        new_mesh_data.update()

        new_obj["wfc_grid_x"] = x
        new_obj["wfc_grid_y"] = y
        new_obj["wfc_grid_z"] = z
        return new_obj

    def get_connected_verts(self, bm, start_vert, visited_indices):
        """Get all bmesh vertices connected to start_vert"""
        # Assumes bm is a valid bmesh object (e.g., from edit mode or new)
        connected_bmesh_verts = []
        to_visit_queue = [start_vert]  # Use a queue for BFS-like traversal

        while to_visit_queue:
            current_bmesh_vert = to_visit_queue.pop(0)  # Dequeue

            if current_bmesh_vert.index in visited_indices:
                continue

            visited_indices.add(current_bmesh_vert.index)
            connected_bmesh_verts.append(current_bmesh_vert)

            for edge in current_bmesh_vert.link_edges:
                other_bmesh_vert = edge.other_vert(current_bmesh_vert)
                if other_bmesh_vert.index not in visited_indices:
                    to_visit_queue.append(other_bmesh_vert)
        return connected_bmesh_verts

    def create_component_from_verts(self, context, bm_source, list_of_bmesh_verts, component_id_suffix,
                                    target_collection):
        """Create a new mesh object from a given list of bmesh vertices and their connected faces."""
        if not list_of_bmesh_verts or len(list_of_bmesh_verts) < self.min_vertex_threshold:
            return None

        # Create a new bmesh to build the component
        bm_component = bmesh.new()

        # Map source bmesh verts to new component bmesh verts
        source_to_component_vert_map = {}

        # Add vertices to the new bmesh
        for src_vert in list_of_bmesh_verts:
            new_comp_vert = bm_component.verts.new(src_vert.co)
            source_to_component_vert_map[src_vert.index] = new_comp_vert

        bm_component.verts.ensure_lookup_table()

        # Reconstruct faces in the new bmesh if all their original vertices are in our list
        for src_face in bm_source.faces:
            component_face_verts = []
            is_valid_face_for_component = True
            for src_vert_in_face in src_face.verts:
                if src_vert_in_face.index in source_to_component_vert_map:
                    component_face_verts.append(source_to_component_vert_map[src_vert_in_face.index])
                else:
                    is_valid_face_for_component = False
                    break  # This face uses verts not in our component

            if is_valid_face_for_component and len(component_face_verts) >= 3:
                try:
                    bm_component.faces.new(component_face_verts)
                except ValueError:
                    # print(f"Skipping face creation for component {component_id_suffix} due to ValueError (e.g., duplicate verts in face).")
                    pass  # Could be due to non-manifold geometry or other issues

        bm_component.faces.ensure_lookup_table()

        if not bm_component.faces:  # If no faces, it's not a valid component
            bm_component.free()
            return None

        # Remove doubles and cleanup within the new component bmesh
        bmesh.ops.remove_doubles(bm_component, verts=bm_component.verts, dist=0.0001)

        # Create a new mesh data-block and object
        new_mesh_data = bpy.data.meshes.new(f"WFC_Comp_{component_id_suffix}")
        bm_component.to_mesh(new_mesh_data)
        bm_component.free()  # Free the bmesh

        new_mesh_data.update()  # Calculate normals, etc.

        if len(new_mesh_data.vertices) < self.min_vertex_threshold:  # Final check after cleanup
            bpy.data.meshes.remove(new_mesh_data)
            return None

        new_obj = bpy.data.objects.new(new_mesh_data.name, new_mesh_data)
        new_obj[f"wfc_comp_id"] = component_id_suffix  # Add custom property

        target_collection.objects.link(new_obj)
        return new_obj

# --- End of WFC_OT_slice_mesh class ---


class WFC_OT_slice_mesh_snapped_old(Operator):
    bl_idname = "mesh.wfc_slice_mesh_snapped_old"
    bl_label = "Slice Mesh (Snapped Grid - Modal)_old"
    bl_options = {'REGISTER', 'UNDO'}

    # --- Internal state for the modal operator ---
    _timer = None
    _input_obj_name = None
    _input_obj_original_hide_select = False  # Store original hide_select state
    _snapped_min_coord = None
    _snapped_max_coord = None
    _cell_dim_x = 0.0
    _cell_dim_y = 0.0
    _cell_dim_z = 0.0
    _num_cells_x = 0
    _num_cells_y = 0
    _num_cells_z = 0
    _current_ix = 0
    _current_iy = 0
    _current_iz = 0
    _component_count = 0
    _total_cells = 0
    _processed_cells = 0
    _slice_collection = None
    _guide_collection = None
    _scene_settings = {}

    def modal(self, context, event):
        # Safe check for object existence using name
        if event.type == 'ESC':
            self.report({'INFO'}, "Slicing cancelled by user.")
            return self.finish(context)

        # Check if input object still exists
        if not self._input_obj_name or self._input_obj_name not in bpy.data.objects:
            self.report({'ERROR'}, f"Input object '{self._input_obj_name}' not found in scene.")
            return self.finish(context)

        if event.type == 'TIMER':
            if self._timer is None:
                return {'FINISHED'}

            if self._current_ix >= self._num_cells_x:
                self.report({'INFO'},
                            f"Finished slicing. Created {self._component_count} components from {self._processed_cells} processed cells.")
                return self.finish(context)

            # Process one cell
            cell_center_world, cell_dimensions_vec = self.calculate_current_cell_props()

            print_progress(self._processed_cells, self._total_cells, self._current_ix, self._current_iy,
                           self._current_iz)

            # Guide Cube Creation
            if self._scene_settings['create_guides'] and self._guide_collection:
                self.create_snapped_guide_cube(
                    cell_center_world - cell_dimensions_vec * 0.5,
                    cell_center_world + cell_dimensions_vec * 0.5,
                    self._current_ix, self._current_iy, self._current_iz, self._guide_collection
                )

            # Boolean Component Creation
            component = self._create_boolean_component_for_snapped_grid(
                context,
                self._input_obj_name,
                cell_center_world,
                cell_dimensions_vec,
                self._current_ix, self._current_iy, self._current_iz,
                self._slice_collection,
                self._scene_settings['min_verts_threshold']
            )
            if component:
                self._component_count += 1

            self._processed_cells += 1

            # Advance to the next cell
            self._current_iz += 1
            if self._current_iz >= self._num_cells_z:
                self._current_iz = 0
                self._current_iy += 1
                if self._current_iy >= self._num_cells_y:
                    self._current_iy = 0
                    self._current_ix += 1

        return {'PASS_THROUGH'}

    def finish(self, context):
        if self._timer:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None

        # Restore the input object's original hide_select state safely
        if self._input_obj_name and self._input_obj_name in bpy.data.objects:
            input_obj = bpy.data.objects[self._input_obj_name]
            input_obj.hide_select = self._input_obj_original_hide_select
            print(f"Successfully restored original object: {self._input_obj_name}")
        elif self._input_obj_name:
            print(f"WARNING: Original input object '{self._input_obj_name}' was removed during processing.")
        else:
            print("WARNING: No original input object name was stored.")

        return {'FINISHED'}

    def calculate_current_cell_props(self):
        current_cell_min_x = self._snapped_min_coord.x + (self._current_ix * self._cell_dim_x)
        current_cell_min_y = self._snapped_min_coord.y + (self._current_iy * self._cell_dim_y)
        current_cell_min_z = self._snapped_min_coord.z + (self._current_iz * self._cell_dim_z)

        cell_center_x = current_cell_min_x + (self._cell_dim_x / 2.0)
        cell_center_y = current_cell_min_y + (self._cell_dim_y / 2.0)
        cell_center_z = current_cell_min_z + (self._cell_dim_z / 2.0)

        cell_center_world = Vector((cell_center_x, cell_center_y, cell_center_z))
        cell_dimensions_vec = Vector((self._cell_dim_x, self._cell_dim_y, self._cell_dim_z))
        return cell_center_world, cell_dimensions_vec

    def invoke(self, context, event):
        # Ensure we're in object mode
        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        input_obj = context.active_object
        if not input_obj or input_obj.type != 'MESH':
            self.report({'ERROR'}, "Please select a mesh object")
            return {'CANCELLED'}

        # Store the name and original hide_select state FIRST
        self._input_obj_name = input_obj.name
        self._input_obj_original_hide_select = input_obj.hide_select
        print(f"Storing input object name: {self._input_obj_name}")

        # Store scene settings at the beginning
        self._scene_settings['cell_size_vec'] = context.scene.wfc_snapped_cell_size.copy()
        self._scene_settings['min_verts_threshold'] = context.scene.wfc_snapped_min_vertex_threshold
        self._scene_settings['create_guides'] = context.scene.wfc_snapped_create_guide_cubes

        print(f"Initializing Snapped Grid Slicing for: {self._input_obj_name}")  # Use stored name
        bpy.context.view_layer.update()

        bbox_corners_world = [input_obj.matrix_world @ Vector(corner) for corner in input_obj.bound_box]
        original_min_world = Vector((min(v.x for v in bbox_corners_world),
                                     min(v.y for v in bbox_corners_world),
                                     min(v.z for v in bbox_corners_world)))
        original_max_world = Vector((max(v.x for v in bbox_corners_world),
                                     max(v.y for v in bbox_corners_world),
                                     max(v.z for v in bbox_corners_world)))

        self._cell_dim_x = self._scene_settings['cell_size_vec'][0]
        self._cell_dim_y = self._scene_settings['cell_size_vec'][1]
        self._cell_dim_z = self._scene_settings['cell_size_vec'][2]

        if self._cell_dim_x <= 0 or self._cell_dim_y <= 0 or self._cell_dim_z <= 0:
            self.report({'ERROR'}, "Cell dimensions must be positive.")
            return {'CANCELLED'}

        self._snapped_min_coord = Vector((
            math.floor(original_min_world.x / self._cell_dim_x) * self._cell_dim_x,
            math.floor(original_min_world.y / self._cell_dim_y) * self._cell_dim_y,
            math.floor(original_min_world.z / self._cell_dim_z) * self._cell_dim_z
        ))
        snapped_max_x = math.ceil(original_max_world.x / self._cell_dim_x) * self._cell_dim_x
        snapped_max_y = math.ceil(original_max_world.y / self._cell_dim_y) * self._cell_dim_y
        snapped_max_z = math.ceil(original_max_world.z / self._cell_dim_z) * self._cell_dim_z

        if snapped_max_x <= self._snapped_min_coord.x: snapped_max_x = self._snapped_min_coord.x + self._cell_dim_x
        if snapped_max_y <= self._snapped_min_coord.y: snapped_max_y = self._snapped_min_coord.y + self._cell_dim_y
        if snapped_max_z <= self._snapped_min_coord.z: snapped_max_z = self._snapped_min_coord.z + self._cell_dim_z
        self._snapped_max_coord = Vector((snapped_max_x, snapped_max_y, snapped_max_z))

        slice_collection_name = f"{self._input_obj_name}_WFC_SnappedSlices"  # Use stored name
        guide_collection_name = f"{self._input_obj_name}_WFC_SnappedGuides"  # Use stored name

        # Clean up existing collections
        for coll_name in [slice_collection_name, guide_collection_name]:
            if coll_name in bpy.data.collections:
                existing_coll = bpy.data.collections[coll_name]
                for ob_in_coll in list(existing_coll.objects):
                    bpy.data.objects.remove(ob_in_coll, do_unlink=True)
                bpy.data.collections.remove(existing_coll)

        self._slice_collection = bpy.data.collections.new(slice_collection_name)
        context.scene.collection.children.link(self._slice_collection)

        if self._scene_settings['create_guides']:
            self._guide_collection = bpy.data.collections.new(guide_collection_name)
            context.scene.collection.children.link(self._guide_collection)

        self._num_cells_x = round((self._snapped_max_coord.x - self._snapped_min_coord.x) / self._cell_dim_x)
        self._num_cells_y = round((self._snapped_max_coord.y - self._snapped_min_coord.y) / self._cell_dim_y)
        self._num_cells_z = round((self._snapped_max_coord.z - self._snapped_min_coord.z) / self._cell_dim_z)

        self._total_cells = self._num_cells_x * self._num_cells_y * self._num_cells_z
        if self._total_cells == 0:
            self.report({'ERROR'}, "Calculated total cells is zero. Check object size and cell dimensions.")
            return {'CANCELLED'}

        self._current_ix = 0
        self._current_iy = 0
        self._current_iz = 0
        self._component_count = 0
        self._processed_cells = 0

        # Use stored name instead of potentially invalid object reference
        print(f"Processing object: {self._input_obj_name} (not locked)")

        # Verify object is still accessible using the stored name
        if self._input_obj_name not in bpy.data.objects:
            self.report({'ERROR'}, "Object became inaccessible")
            return {'CANCELLED'}

        context.window_manager.modal_handler_add(self)
        self._timer = context.window_manager.event_timer_add(0.01, window=context.window)

        return {'RUNNING_MODAL'}

    def create_snapped_guide_cube(self, cell_min_world, cell_max_world, x, y, z, guide_collection_ref):
        if not guide_collection_ref:
            return

        cube_center_world = (cell_min_world + cell_max_world) * 0.5
        cube_dimensions_world = cell_max_world - cell_min_world

        # Store current context
        original_active = bpy.context.active_object
        original_selection = bpy.context.selected_objects.copy()

        bpy.ops.mesh.primitive_cube_add(location=cube_center_world, scale=(1, 1, 1))
        guide_obj = bpy.context.active_object
        guide_obj.name = f"SnappedGuide_{x}_{y}_{z}"
        guide_obj.scale = cube_dimensions_world * 0.5
        guide_obj.display_type = 'WIRE'
        guide_obj.hide_render = True

        if guide_obj.name in bpy.context.scene.collection.objects:
            bpy.context.scene.collection.objects.unlink(guide_obj)
        if guide_obj.name not in guide_collection_ref.objects:
            guide_collection_ref.objects.link(guide_obj)

        # Restore context
        bpy.context.view_layer.objects.active = original_active
        bpy.ops.object.select_all(action='DESELECT')
        for obj in original_selection:
            if obj.name in bpy.data.objects:
                obj.select_set(True)

    def _create_boolean_component_for_snapped_grid(self, context,
                                                   original_obj_name_to_duplicate,
                                                   cutter_cube_center_world, cutter_cube_dimensions_world,
                                                   grid_x, grid_y, grid_z, target_collection,
                                                   min_verts_threshold):

        # Store original context state
        func_call_initial_active = context.view_layer.objects.active
        func_call_initial_selection = context.selected_objects.copy()
        func_call_initial_mode = context.mode

        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        bool_cutter_obj = None
        object_to_be_modified = None
        component_created = False

        print(f"--- Helper for cell {grid_x},{grid_y},{grid_z} ---")

        original_obj_ref = bpy.data.objects.get(original_obj_name_to_duplicate)

        if not original_obj_ref:
            print(f"HELPER ENTRY: Original object '{original_obj_name_to_duplicate}' NOT FOUND.")
            self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                  func_call_initial_mode)
            return None

        print(
            f"HELPER ENTRY: Original object reference: Name: {original_obj_ref.name}, Verts: {len(original_obj_ref.data.vertices)}")

        try:
            # 1. Create Boolean Cutter
            bpy.ops.object.select_all(action='DESELECT')
            bpy.ops.mesh.primitive_cube_add(location=cutter_cube_center_world, scale=(1, 1, 1))
            bool_cutter_obj = context.active_object
            bool_cutter_obj.name = f"Cutter_{grid_x}_{grid_y}_{grid_z}"
            bool_cutter_obj.scale = cutter_cube_dimensions_world * 0.5
            print(f"Created Cutter: {bool_cutter_obj.name}")

            # 2. Duplicate the original object
            print(f"Preparing to duplicate: '{original_obj_ref.name}'")
            bpy.ops.object.select_all(action='DESELECT')
            original_obj_ref.select_set(True)
            context.view_layer.objects.active = original_obj_ref

            bpy.ops.object.duplicate(linked=False)

            object_to_be_modified = context.active_object
            object_to_be_modified.name = f"TempIntersect_{grid_x}_{grid_y}_{grid_z}"
            print(f"Created duplicate: '{object_to_be_modified.name}'")

            # Ensure duplicate is in the scene
            if object_to_be_modified.name not in context.scene.collection.objects:
                context.scene.collection.objects.link(object_to_be_modified)

            # 3. Apply Boolean to the duplicate
            bpy.ops.object.select_all(action='DESELECT')
            object_to_be_modified.select_set(True)
            context.view_layer.objects.active = object_to_be_modified

            mod = object_to_be_modified.modifiers.new(name="SnappedSliceBool", type='BOOLEAN')
            mod.operation = 'INTERSECT'
            mod.object = bool_cutter_obj
            mod.solver = 'EXACT'

            print(f"Applying boolean to '{object_to_be_modified.name}' using '{bool_cutter_obj.name}'")
            bpy.context.view_layer.update()

            try:
                bpy.ops.object.modifier_apply(modifier="SnappedSliceBool")
            except RuntimeError as e_apply:
                print(f"Boolean apply (EXACT) failed: {e_apply}")
                if "SnappedSliceBool" in object_to_be_modified.modifiers:
                    object_to_be_modified.modifiers.remove(object_to_be_modified.modifiers["SnappedSliceBool"])

                mod = object_to_be_modified.modifiers.new(name="SnappedSliceBoolFast", type='BOOLEAN')
                mod.operation = 'INTERSECT'
                mod.object = bool_cutter_obj
                mod.solver = 'FAST'
                print(f"Retrying boolean with FAST solver")

                try:
                    bpy.ops.object.modifier_apply(modifier="SnappedSliceBoolFast")
                except RuntimeError as e_apply_fast:
                    print(f"Boolean apply (FAST) also failed: {e_apply_fast}")

            print(f"After boolean, duplicate verts: {len(object_to_be_modified.data.vertices)}")

            # 4. Check Result and Finalize
            if len(object_to_be_modified.data.vertices) >= min_verts_threshold:
                bpy.ops.object.select_all(action='DESELECT')
                object_to_be_modified.select_set(True)
                context.view_layer.objects.active = object_to_be_modified

                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.mesh.select_all(action='SELECT')
                bpy.ops.mesh.remove_doubles(threshold=0.0001)
                bpy.ops.object.mode_set(mode='OBJECT')

                if len(object_to_be_modified.data.vertices) >= min_verts_threshold:
                    object_to_be_modified.name = f"WFC_SnappedComponent_{grid_x}_{grid_y}_{grid_z}"
                    object_to_be_modified["wfc_grid_indices"] = (grid_x, grid_y, grid_z)

                    if object_to_be_modified.name in context.scene.collection.objects:
                        context.scene.collection.objects.unlink(object_to_be_modified)
                    if object_to_be_modified.name not in target_collection.objects:
                        target_collection.objects.link(object_to_be_modified)

                    component_created = True
                    print(f"Successfully created component: {object_to_be_modified.name}")

                    if bool_cutter_obj and bool_cutter_obj.name in bpy.data.objects:
                        bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)
                        bool_cutter_obj = None

                    self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                          func_call_initial_mode)
                    return object_to_be_modified

            if not component_created:
                print(
                    f"Cell {grid_x},{grid_y},{grid_z}: Result too small ({len(object_to_be_modified.data.vertices)} verts)")

        except Exception as e:
            print(f"EXCEPTION in boolean component creation for cell {grid_x},{grid_y},{grid_z}: {e}")
            import traceback
            traceback.print_exc()
        finally:
            # Cleanup
            if bool_cutter_obj and bool_cutter_obj.name in bpy.data.objects:
                bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)

            if object_to_be_modified and not component_created and object_to_be_modified.name in bpy.data.objects:
                print(f"Cleaning up failed object: {object_to_be_modified.name}")
                bpy.data.objects.remove(object_to_be_modified, do_unlink=True)

            self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                  func_call_initial_mode)

        return None

    def _restore_context(self, context, original_active, original_selection, original_mode):
        """Safely restore the original context state"""
        try:
            # First ensure we're in object mode
            if context.mode != 'OBJECT':
                try:
                    bpy.ops.object.mode_set(mode='OBJECT')
                except RuntimeError:
                    pass

            # Clear current selection
            bpy.ops.object.select_all(action='DESELECT')

            # Restore selection
            for obj in original_selection:
                if obj and obj.name in bpy.data.objects:
                    try:
                        obj.select_set(True)
                    except ReferenceError:
                        # Object was deleted, skip
                        pass

            # Restore active object
            if original_active and original_active.name in bpy.data.objects:
                try:
                    context.view_layer.objects.active = original_active
                except ReferenceError:
                    # Object was deleted, set to None
                    context.view_layer.objects.active = None

            # Restore mode only if we have an active object
            if context.view_layer.objects.active and context.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except RuntimeError:
                    print(f"Could not restore mode to {original_mode}")

        except Exception as e:
            print(f"Warning: Exception during _restore_context: {e}")


def print_progress(processed, total, x, y, z):
    """Print progress information"""
    percentage = (processed / total) * 100 if total > 0 else 0
    print(f"Processing: {processed}/{total} ({percentage:.2f}%) - Current Cell: [{x},{y},{z}]")



# optimized?
class WFC_OT_slice_mesh_snapped(Operator):
    bl_idname = "mesh.wfc_slice_mesh_snapped"
    bl_label = "Slice Mesh (Snapped Grid - Optimized)"
    bl_options = {'REGISTER', 'UNDO'}

    # Batch processing parameters
    cells_per_batch: IntProperty(
        name="Cells Per Batch",
        description="Number of cells to process in each timer event",
        default=3,  # Process multiple cells per timer tick
        min=1,
        max=20
    )

    # --- Internal state ---
    _timer = None
    _input_obj_name = None
    _input_obj_original_hide_select = False
    _snapped_min_coord = None
    _snapped_max_coord = None
    _cell_dim_x = 0.0
    _cell_dim_y = 0.0
    _cell_dim_z = 0.0
    _num_cells_x = 0
    _num_cells_y = 0
    _num_cells_z = 0
    _current_ix = 0
    _current_iy = 0
    _current_iz = 0
    _component_count = 0
    _total_cells = 0
    _processed_cells = 0
    _slice_collection = None
    _guide_collection = None
    _scene_settings = {}
    # Optimization: Cache the original mesh data as bmesh
    _cached_bmesh = None
    _original_obj_matrix = None

    def modal(self, context, event):
        if event.type == 'ESC':
            self.cleanup_cached_data()
            self.report({'INFO'}, "Slicing cancelled by user.")
            return self.finish(context)

        # Check if input object still exists
        if not self._input_obj_name or self._input_obj_name not in bpy.data.objects:
            self.cleanup_cached_data()
            self.report({'ERROR'}, f"Input object '{self._input_obj_name}' not found in scene.")
            return self.finish(context)

        if event.type == 'TIMER':
            if self._timer is None:
                return {'FINISHED'}

            if self._current_ix >= self._num_cells_x:
                self.cleanup_cached_data()
                self.report({'INFO'},
                            f"Finished slicing. Created {self._component_count} components from {self._processed_cells} processed cells.")
                return self.finish(context)

            # OPTIMIZATION 1: Process multiple cells per timer event
            cells_processed_this_batch = 0
            while (cells_processed_this_batch < self.cells_per_batch and
                   self._current_ix < self._num_cells_x):

                self.process_single_cell(context)
                cells_processed_this_batch += 1

                # Advance to next cell
                self._current_iz += 1
                if self._current_iz >= self._num_cells_z:
                    self._current_iz = 0
                    self._current_iy += 1
                    if self._current_iy >= self._num_cells_y:
                        self._current_iy = 0
                        self._current_ix += 1

        return {'PASS_THROUGH'}
    def finish(self, context):
        if self._timer:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None

        # Restore the input object's original hide_select state safely
        if self._input_obj_name and self._input_obj_name in bpy.data.objects:
            input_obj = bpy.data.objects[self._input_obj_name]
            input_obj.hide_select = self._input_obj_original_hide_select
            print(f"Successfully restored original object: {self._input_obj_name}")
        elif self._input_obj_name:
            print(f"WARNING: Original input object '{self._input_obj_name}' was removed during processing.")
        else:
            print("WARNING: No original input object name was stored.")

        return {'FINISHED'}

    def process_single_cell(self, context):
        """Process a single cell - optimized version"""
        cell_center_world, cell_dimensions_vec = self.calculate_current_cell_props()

        if self._processed_cells % 10 == 0:  # Print progress less frequently
            print_progress(self._processed_cells, self._total_cells,
                           self._current_ix, self._current_iy, self._current_iz)

        # Guide Cube Creation (unchanged)
        if self._scene_settings['create_guides'] and self._guide_collection:
            self.create_snapped_guide_cube(
                cell_center_world - cell_dimensions_vec * 0.5,
                cell_center_world + cell_dimensions_vec * 0.5,
                self._current_ix, self._current_iy, self._current_iz,
                self._guide_collection
            )

        # OPTIMIZATION 2: Use cached bmesh-based intersection
        component = self._create_optimized_component(
            context, cell_center_world, cell_dimensions_vec,
            self._current_ix, self._current_iy, self._current_iz
        )

        if component:
            self._component_count += 1

        self._processed_cells += 1

    def calculate_current_cell_props(self):
        current_cell_min_x = self._snapped_min_coord.x + (self._current_ix * self._cell_dim_x)
        current_cell_min_y = self._snapped_min_coord.y + (self._current_iy * self._cell_dim_y)
        current_cell_min_z = self._snapped_min_coord.z + (self._current_iz * self._cell_dim_z)

        cell_center_x = current_cell_min_x + (self._cell_dim_x / 2.0)
        cell_center_y = current_cell_min_y + (self._cell_dim_y / 2.0)
        cell_center_z = current_cell_min_z + (self._cell_dim_z / 2.0)

        cell_center_world = Vector((cell_center_x, cell_center_y, cell_center_z))
        cell_dimensions_vec = Vector((self._cell_dim_x, self._cell_dim_y, self._cell_dim_z))
        return cell_center_world, cell_dimensions_vec

    def invoke(self, context, event):
        # Ensure we're in object mode at the very start
        if context.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except RuntimeError as e:
                self.report({'ERROR'}, f"Could not switch to Object Mode: {e}")
                return {'CANCELLED'}

        # Get the input object from context first
        input_obj_from_context = context.active_object
        if not input_obj_from_context or input_obj_from_context.type != 'MESH':
            self.report({'ERROR'}, "Please select a valid mesh object")
            return {'CANCELLED'}

        # NOW assign the name and store the original hide_select state
        self._input_obj_name = input_obj_from_context.name
        self._input_obj_original_hide_select = input_obj_from_context.hide_select
        print(f"Storing input object name: {self._input_obj_name}")

        # --- Store scene settings at the beginning ---
        self._scene_settings['cell_size_vec'] = context.scene.wfc_snapped_cell_size.copy()
        self._scene_settings['min_verts_threshold'] = context.scene.wfc_snapped_min_vertex_threshold
        self._scene_settings['create_guides'] = context.scene.wfc_snapped_create_guide_cubes

        print(f"Initializing Snapped Grid Slicing for: {self._input_obj_name}")
        bpy.context.view_layer.update()  # Ensure transforms are up-to-date

        # Use the fresh reference for calculations
        current_input_obj = bpy.data.objects.get(self._input_obj_name)  # Get it by name now that it's set
        if not current_input_obj:  # Should not happen if the above checks passed
            self.report({'ERROR'}, f"Input object '{self._input_obj_name}' became invalid immediately.")
            return {'CANCELLED'}

        # OPTIMIZATION 3: Pre-cache the original mesh as bmesh
        self._original_obj_matrix = current_input_obj.matrix_world.copy()

        self._cached_bmesh = bmesh.new()
        self._cached_bmesh.from_mesh(current_input_obj.data)
        # Only transform to world space if you plan to do ALL bmesh operations in world space.
        # If your bmesh boolean for the cutter is also in world space, this is fine.
        # Otherwise, it might be better to keep _cached_bmesh in local space and transform
        # the cutter cube's bmesh to the original object's local space.
        # For now, assuming world space operations:
        self._cached_bmesh.transform(self._original_obj_matrix)
        self._cached_bmesh.faces.ensure_lookup_table()
        self._cached_bmesh.verts.ensure_lookup_table()

        # --- Bounding box and grid calculations (using current_input_obj) ---
        bbox_corners_world = [current_input_obj.matrix_world @ Vector(corner) for corner in current_input_obj.bound_box]
        original_min_world = Vector((min(v.x for v in bbox_corners_world),
                                     min(v.y for v in bbox_corners_world),
                                     min(v.z for v in bbox_corners_world)))
        original_max_world = Vector((max(v.x for v in bbox_corners_world),
                                     max(v.y for v in bbox_corners_world),
                                     max(v.z for v in bbox_corners_world)))

        # SET CELL DIMENSIONS FIRST - this is crucial for _build_spatial_index()
        self._cell_dim_x = self._scene_settings['cell_size_vec'][0]
        self._cell_dim_y = self._scene_settings['cell_size_vec'][1]
        self._cell_dim_z = self._scene_settings['cell_size_vec'][2]

        if self._cell_dim_x <= 0 or self._cell_dim_y <= 0 or self._cell_dim_z <= 0:
            self.report({'ERROR'}, "Cell dimensions must be positive.")
            self.cleanup_cached_data()  # Cleanup if cancelling
            return {'CANCELLED'}

        # NOW build spatial index AFTER cell dimensions are set
        self._build_spatial_index()

        self._snapped_min_coord = Vector((
            math.floor(original_min_world.x / self._cell_dim_x) * self._cell_dim_x,
            math.floor(original_min_world.y / self._cell_dim_y) * self._cell_dim_y,
            math.floor(original_min_world.z / self._cell_dim_z) * self._cell_dim_z
        ))

        snapped_max_x = math.ceil(original_max_world.x / self._cell_dim_x) * self._cell_dim_x
        snapped_max_y = math.ceil(original_max_world.y / self._cell_dim_y) * self._cell_dim_y
        snapped_max_z = math.ceil(original_max_world.z / self._cell_dim_z) * self._cell_dim_z

        if snapped_max_x <= self._snapped_min_coord.x: snapped_max_x = self._snapped_min_coord.x + self._cell_dim_x
        if snapped_max_y <= self._snapped_min_coord.y: snapped_max_y = self._snapped_min_coord.y + self._cell_dim_y
        if snapped_max_z <= self._snapped_min_coord.z: snapped_max_z = self._snapped_min_coord.z + self._cell_dim_z

        self._snapped_max_coord = Vector((snapped_max_x, snapped_max_y, snapped_max_z))

        slice_collection_name = f"{self._input_obj_name}_WFC_SnappedSlices"  # Use stored name
        guide_collection_name = f"{self._input_obj_name}_WFC_SnappedGuides"

        for coll_name in [slice_collection_name, guide_collection_name]:
            if coll_name in bpy.data.collections:
                existing_coll = bpy.data.collections[coll_name]
                for ob_in_coll in list(existing_coll.objects):
                    bpy.data.objects.remove(ob_in_coll, do_unlink=True)
                bpy.data.collections.remove(existing_coll)

        self._slice_collection = bpy.data.collections.new(slice_collection_name)
        context.scene.collection.children.link(self._slice_collection)

        if self._scene_settings['create_guides']:
            self._guide_collection = bpy.data.collections.new(guide_collection_name)
            context.scene.collection.children.link(self._guide_collection)

        self._num_cells_x = round((self._snapped_max_coord.x - self._snapped_min_coord.x) / self._cell_dim_x)
        self._num_cells_y = round((self._snapped_max_coord.y - self._snapped_min_coord.y) / self._cell_dim_y)
        self._num_cells_z = round((self._snapped_max_coord.z - self._snapped_min_coord.z) / self._cell_dim_z)

        self._total_cells = self._num_cells_x * self._num_cells_y * self._num_cells_z
        if self._total_cells == 0:
            self.report({'ERROR'}, "Calculated total cells is zero. Check object size and cell dimensions.")
            self.cleanup_cached_data()
            return {'CANCELLED'}

        self._current_ix = 0
        self._current_iy = 0
        self._current_iz = 0
        self._component_count = 0
        self._processed_cells = 0

        # "Lock" the input object using its name for safety
        obj_to_lock = bpy.data.objects.get(self._input_obj_name)
        if obj_to_lock:
            obj_to_lock.hide_select = True
        else:  # Should have been caught earlier, but as a safeguard
            self.report({'ERROR'}, "Original object disappeared before locking.")
            self.cleanup_cached_data()
            return {'CANCELLED'}

        print(f"Processing object: {self._input_obj_name} (locked for selection)")

        context.window_manager.modal_handler_add(self)
        self._timer = context.window_manager.event_timer_add(0.01, window=context.window)

        return {'RUNNING_MODAL'}

    def _build_spatial_index(self):
        """Build a spatial index for faster intersection queries"""
        # Simple spatial hash - divide space into larger chunks
        self._spatial_hash = {}
        hash_cell_size = max(self._cell_dim_x, self._cell_dim_y, self._cell_dim_z) * 2

        for face in self._cached_bmesh.faces:
            # Get face bounds
            face_verts = [v.co for v in face.verts]
            face_min = Vector((min(v.x for v in face_verts),
                               min(v.y for v in face_verts),
                               min(v.z for v in face_verts)))
            face_max = Vector((max(v.x for v in face_verts),
                               max(v.y for v in face_verts),
                               max(v.z for v in face_verts)))

            # Hash face to spatial cells
            min_hash = (int(face_min.x // hash_cell_size),
                        int(face_min.y // hash_cell_size),
                        int(face_min.z // hash_cell_size))
            max_hash = (int(face_max.x // hash_cell_size),
                        int(face_max.y // hash_cell_size),
                        int(face_max.z // hash_cell_size))

            for hx in range(min_hash[0], max_hash[0] + 1):
                for hy in range(min_hash[1], max_hash[1] + 1):
                    for hz in range(min_hash[2], max_hash[2] + 1):
                        hash_key = (hx, hy, hz)
                        if hash_key not in self._spatial_hash:
                            self._spatial_hash[hash_key] = []
                        self._spatial_hash[hash_key].append(face)

    def _create_optimized_component(self, context, cell_center_world, cell_dimensions_vec, grid_x, grid_y, grid_z):
        """Optimized component creation using bmesh operations"""

        # OPTIMIZATION 4: Early spatial culling
        cell_min = cell_center_world - cell_dimensions_vec * 0.5
        cell_max = cell_center_world + cell_dimensions_vec * 0.5

        # Get potentially intersecting faces using spatial hash
        hash_cell_size = max(self._cell_dim_x, self._cell_dim_y, self._cell_dim_z) * 2
        min_hash = (int(cell_min.x // hash_cell_size),
                    int(cell_min.y // hash_cell_size),
                    int(cell_min.z // hash_cell_size))
        max_hash = (int(cell_max.x // hash_cell_size),
                    int(cell_max.y // hash_cell_size),
                    int(cell_max.z // hash_cell_size))

        potentially_intersecting_faces = set()
        for hx in range(min_hash[0], max_hash[0] + 1):
            for hy in range(min_hash[1], max_hash[1] + 1):
                for hz in range(min_hash[2], max_hash[2] + 1):
                    hash_key = (hx, hy, hz)
                    if hash_key in self._spatial_hash:
                        potentially_intersecting_faces.update(self._spatial_hash[hash_key])

        if not potentially_intersecting_faces:
            # Fall back to checking all faces if spatial hash is too coarse
            bbox_intersects = False
            for face in self._cached_bmesh.faces:
                face_verts = [v.co for v in face.verts]
                face_min = Vector((min(v.x for v in face_verts),
                                   min(v.y for v in face_verts),
                                   min(v.z for v in face_verts)))
                face_max = Vector((max(v.x for v in face_verts),
                                   max(v.y for v in face_verts),
                                   max(v.z for v in face_verts)))

                # Check if face bounding box intersects cell bounding box
                if (face_max.x >= cell_min.x and face_min.x <= cell_max.x and
                        face_max.y >= cell_min.y and face_min.y <= cell_max.y and
                        face_max.z >= cell_min.z and face_min.z <= cell_max.z):
                    bbox_intersects = True
                    break

            if not bbox_intersects:
                return None  # No geometry in this cell

        # Fall back to the original boolean method for reliability
        return self._create_boolean_component_for_snapped_grid(
            context, self._input_obj_name, cell_center_world, cell_dimensions_vec,
            grid_x, grid_y, grid_z, self._slice_collection,
            self._scene_settings['min_verts_threshold'])

    def cleanup_cached_data(self):
        """Clean up cached bmesh data"""
        if self._cached_bmesh:
            self._cached_bmesh.free()
            self._cached_bmesh = None
        self._spatial_hash = None

    def _create_boolean_component_for_snapped_grid(self, context,
                                                   original_obj_name_to_duplicate,
                                                   cutter_cube_center_world, cutter_cube_dimensions_world,
                                                   grid_x, grid_y, grid_z, target_collection,
                                                   min_verts_threshold):

        # Store original context state
        func_call_initial_active = context.view_layer.objects.active
        func_call_initial_selection = context.selected_objects.copy()
        func_call_initial_mode = context.mode

        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        bool_cutter_obj = None
        object_to_be_modified = None
        component_created = False

        print(f"--- Helper for cell {grid_x},{grid_y},{grid_z} ---")

        original_obj_ref = bpy.data.objects.get(original_obj_name_to_duplicate)

        if not original_obj_ref:
            print(f"HELPER ENTRY: Original object '{original_obj_name_to_duplicate}' NOT FOUND.")
            self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                  func_call_initial_mode)
            return None

        print(
            f"HELPER ENTRY: Original object reference: Name: {original_obj_ref.name}, Verts: {len(original_obj_ref.data.vertices)}")

        try:
            # 1. Create Boolean Cutter
            bpy.ops.object.select_all(action='DESELECT')
            bpy.ops.mesh.primitive_cube_add(location=cutter_cube_center_world, scale=(1, 1, 1))
            bool_cutter_obj = context.active_object
            bool_cutter_obj.name = f"Cutter_{grid_x}_{grid_y}_{grid_z}"
            bool_cutter_obj.scale = cutter_cube_dimensions_world * 0.5
            print(f"Created Cutter: {bool_cutter_obj.name}")

            # 2. Duplicate the original object - IMPORTANT: Don't select the original!
            print(f"Preparing to duplicate: '{original_obj_ref.name}'")

            # CRITICAL FIX: Ensure original object is deselected and not active before duplication
            bpy.ops.object.select_all(action='DESELECT')

            # Temporarily unlock the original object for duplication only
            original_was_hidden = original_obj_ref.hide_select
            original_obj_ref.hide_select = False

            # Select and activate ONLY the original object
            original_obj_ref.select_set(True)
            context.view_layer.objects.active = original_obj_ref

            # Ensure the original object is properly selected and active
            bpy.context.view_layer.update()

            if context.active_object != original_obj_ref:
                print(f"ERROR: Failed to set original object as active. Active: {context.active_object}")
                original_obj_ref.hide_select = original_was_hidden  # Restore lock state
                self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                      func_call_initial_mode)
                return None

            # Perform duplication
            bpy.ops.object.duplicate(linked=False)
            object_to_be_modified = context.active_object

            # CRITICAL: Immediately restore the lock on the original object
            original_obj_ref.hide_select = original_was_hidden

            # Verify we have a different object
            if object_to_be_modified == original_obj_ref:
                print(f"ERROR: Duplicate operation failed - same object returned")
                self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                      func_call_initial_mode)
                return None

            object_to_be_modified.name = f"TempIntersect_{grid_x}_{grid_y}_{grid_z}"
            print(f"Created duplicate: '{object_to_be_modified.name}' (Original: {original_obj_ref.name})")

            # Verify original object still exists
            if original_obj_name_to_duplicate not in bpy.data.objects:
                print(
                    f"CRITICAL ERROR: Original object '{original_obj_name_to_duplicate}' disappeared after duplication!")
                if object_to_be_modified and object_to_be_modified.name in bpy.data.objects:
                    bpy.data.objects.remove(object_to_be_modified, do_unlink=True)
                self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                      func_call_initial_mode)
                return None

            # Ensure duplicate is in the scene
            if object_to_be_modified.name not in context.scene.collection.objects:
                context.scene.collection.objects.link(object_to_be_modified)

            # 3. Apply Boolean to the duplicate (NOT the original)
            bpy.ops.object.select_all(action='DESELECT')
            object_to_be_modified.select_set(True)
            context.view_layer.objects.active = object_to_be_modified

            # Double-check we're working on the duplicate, not the original
            if context.active_object == original_obj_ref:
                print(f"CRITICAL ERROR: About to modify original object instead of duplicate!")
                if object_to_be_modified and object_to_be_modified.name in bpy.data.objects:
                    bpy.data.objects.remove(object_to_be_modified, do_unlink=True)
                self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                      func_call_initial_mode)
                return None

            mod = object_to_be_modified.modifiers.new(name="SnappedSliceBool", type='BOOLEAN')
            mod.operation = 'INTERSECT'
            mod.object = bool_cutter_obj
            mod.solver = 'EXACT'

            print(f"Applying boolean to '{object_to_be_modified.name}' using '{bool_cutter_obj.name}'")
            bpy.context.view_layer.update()

            try:
                bpy.ops.object.modifier_apply(modifier="SnappedSliceBool")
            except RuntimeError as e_apply:
                print(f"Boolean apply (EXACT) failed: {e_apply}")
                if "SnappedSliceBool" in object_to_be_modified.modifiers:
                    object_to_be_modified.modifiers.remove(object_to_be_modified.modifiers["SnappedSliceBool"])

                mod = object_to_be_modified.modifiers.new(name="SnappedSliceBoolFast", type='BOOLEAN')
                mod.operation = 'INTERSECT'
                mod.object = bool_cutter_obj
                mod.solver = 'FAST'
                print(f"Retrying boolean with FAST solver")

                try:
                    bpy.ops.object.modifier_apply(modifier="SnappedSliceBoolFast")
                except RuntimeError as e_apply_fast:
                    print(f"Boolean apply (FAST) also failed: {e_apply_fast}")

            print(f"After boolean, duplicate verts: {len(object_to_be_modified.data.vertices)}")

            # Verify original object STILL exists after boolean operations
            if original_obj_name_to_duplicate not in bpy.data.objects:
                print(
                    f"CRITICAL ERROR: Original object '{original_obj_name_to_duplicate}' disappeared during boolean operations!")
                if object_to_be_modified and object_to_be_modified.name in bpy.data.objects:
                    bpy.data.objects.remove(object_to_be_modified, do_unlink=True)
                self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                      func_call_initial_mode)
                return None

            # 4. Check Result and Finalize
            if len(object_to_be_modified.data.vertices) >= min_verts_threshold:
                bpy.ops.object.select_all(action='DESELECT')
                object_to_be_modified.select_set(True)
                context.view_layer.objects.active = object_to_be_modified

                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.mesh.select_all(action='SELECT')
                bpy.ops.mesh.remove_doubles(threshold=0.0001)
                bpy.ops.object.mode_set(mode='OBJECT')

                if len(object_to_be_modified.data.vertices) >= min_verts_threshold:
                    object_to_be_modified.name = f"WFC_SnappedComponent_{grid_x}_{grid_y}_{grid_z}"
                    object_to_be_modified["wfc_grid_indices"] = (grid_x, grid_y, grid_z)

                    if object_to_be_modified.name in context.scene.collection.objects:
                        context.scene.collection.objects.unlink(object_to_be_modified)
                    if object_to_be_modified.name not in target_collection.objects:
                        target_collection.objects.link(object_to_be_modified)

                    component_created = True
                    print(f"Successfully created component: {object_to_be_modified.name}")

                    if bool_cutter_obj and bool_cutter_obj.name in bpy.data.objects:
                        bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)
                        bool_cutter_obj = None

                    # Final verification that original still exists
                    if original_obj_name_to_duplicate in bpy.data.objects:
                        print(f"SUCCESS: Original object '{original_obj_name_to_duplicate}' preserved")
                    else:
                        print(f"WARNING: Original object '{original_obj_name_to_duplicate}' missing at end")

                    self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                          func_call_initial_mode)
                    return object_to_be_modified

            if not component_created:
                print(
                    f"Cell {grid_x},{grid_y},{grid_z}: Result too small ({len(object_to_be_modified.data.vertices)} verts)")

        except Exception as e:
            print(f"EXCEPTION in boolean component creation for cell {grid_x},{grid_y},{grid_z}: {e}")
            import traceback
            traceback.print_exc()
        finally:
            # Cleanup
            if bool_cutter_obj and bool_cutter_obj.name in bpy.data.objects:
                bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)

            if object_to_be_modified and not component_created and object_to_be_modified.name in bpy.data.objects:
                print(f"Cleaning up failed object: {object_to_be_modified.name}")
                bpy.data.objects.remove(object_to_be_modified, do_unlink=True)

            self._restore_context(context, func_call_initial_active, func_call_initial_selection,
                                  func_call_initial_mode)

        return None

    def _restore_context(self, context, original_active, original_selection, original_mode):
        """Safely restore the original context state"""
        try:
            # First ensure we're in object mode
            if context.mode != 'OBJECT':
                try:
                    bpy.ops.object.mode_set(mode='OBJECT')
                except RuntimeError:
                    pass

            # Clear current selection
            bpy.ops.object.select_all(action='DESELECT')

            # Restore selection
            for obj in original_selection:
                if obj and obj.name in bpy.data.objects:
                    try:
                        obj.select_set(True)
                    except ReferenceError:
                        # Object was deleted, skip
                        pass

            # Restore active object
            if original_active and original_active.name in bpy.data.objects:
                try:
                    context.view_layer.objects.active = original_active
                except ReferenceError:
                    # Object was deleted, set to None
                    context.view_layer.objects.active = None

            # Restore mode only if we have an active object
            if context.view_layer.objects.active and context.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except RuntimeError:
                    print(f"Could not restore mode to {original_mode}")

        except Exception as e:
            print(f"Warning: Exception during _restore_context: {e}")


class WFC_OT_slice_mesh_snapped_blocking(Operator):
    """Slice selected mesh using a grid snapped to cell size, covering the whole model"""
    bl_idname = "mesh.wfc_slice_mesh_snapped_blocking"
    bl_label = "Slice Mesh (Snapped Grid)_blocking"
    bl_options = {'REGISTER', 'UNDO'}


    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'

    def execute(self, context):
        obj = context.active_object
        # --- READ SETTINGS FROM SCENE ---
        cell_size_vec = context.scene.wfc_snapped_cell_size
        min_verts_threshold = context.scene.wfc_snapped_min_vertex_threshold
        create_guides = context.scene.wfc_snapped_create_guide_cubes
        # --- END READ SETTINGS ---

        if not obj or obj.type != 'MESH':
            self.report({'ERROR'}, "Please select a mesh object")
            return {'CANCELLED'}

        print(f"Processing (Snapped Grid) object: {obj.name}")
        bpy.context.view_layer.update()  # Ensure transforms are up to date

        # 1. Get Original Bounding Box (World Space)
        bbox_corners_world = [obj.matrix_world @ Vector(corner) for corner in obj.bound_box]
        original_min_world = Vector((min(v.x for v in bbox_corners_world),
                                     min(v.y for v in bbox_corners_world),
                                     min(v.z for v in bbox_corners_world)))
        original_max_world = Vector((max(v.x for v in bbox_corners_world),
                                     max(v.y for v in bbox_corners_world),
                                     max(v.z for v in bbox_corners_world)))

        print(f"Original Min: {original_min_world}, Original Max: {original_max_world}")

        # 2. Cell Size (from scene properties)
        cell_dim_x = cell_size_vec[0]
        cell_dim_y = cell_size_vec[1]
        cell_dim_z = cell_size_vec[2]

        if cell_dim_x <= 0 or cell_dim_y <= 0 or cell_dim_z <= 0:
            self.report({'ERROR'}, "Cell dimensions must be positive.")
            return {'CANCELLED'}

        # 3. Calculate Snapped Bounding Box (Logic as before)
        snapped_min_x = math.floor(original_min_world.x / cell_dim_x) * cell_dim_x
        snapped_min_y = math.floor(original_min_world.y / cell_dim_y) * cell_dim_y
        snapped_min_z = math.floor(original_min_world.z / cell_dim_z) * cell_dim_z

        snapped_max_x = math.ceil(original_max_world.x / cell_dim_x) * cell_dim_x
        snapped_max_y = math.ceil(original_max_world.y / cell_dim_y) * cell_dim_y
        snapped_max_z = math.ceil(original_max_world.z / cell_dim_z) * cell_dim_z

        # Handle cases where max is snapped to the same or lower than min due to tiny objects
        if snapped_max_x <= snapped_min_x: snapped_max_x = snapped_min_x + cell_dim_x
        if snapped_max_y <= snapped_min_y: snapped_max_y = snapped_min_y + cell_dim_y
        if snapped_max_z <= snapped_min_z: snapped_max_z = snapped_min_z + cell_dim_z

        snapped_min_coord = Vector((snapped_min_x, snapped_min_y, snapped_min_z))
        snapped_max_coord = Vector((snapped_max_x, snapped_max_y, snapped_max_z))

        print(f"Snapped Min: {snapped_min_coord}, Snapped Max: {snapped_max_coord}")

        # --- Setup Collections (similar to your other operator) ---
        slice_collection_name = f"{obj.name}_WFC_SnappedSlices"
        guide_collection_name = f"{obj.name}_WFC_SnappedGuides"

        for coll_name in [slice_collection_name, guide_collection_name]:
            if coll_name in bpy.data.collections:
                existing_coll = bpy.data.collections[coll_name]
                for ob_in_coll in list(existing_coll.objects):
                    bpy.data.objects.remove(ob_in_coll, do_unlink=True)
                bpy.data.collections.remove(existing_coll)

        slice_collection = bpy.data.collections.new(slice_collection_name)
        context.scene.collection.children.link(slice_collection)

        guide_collection = None
        if create_guides:  # Use the scene property
            guide_collection = bpy.data.collections.new(guide_collection_name)
            context.scene.collection.children.link(guide_collection)
        # --- End Collection Setup ---

        component_count = 0
        num_cells_x = round((snapped_max_coord.x - snapped_min_coord.x) / cell_dim_x)
        num_cells_y = round((snapped_max_coord.y - snapped_min_coord.y) / cell_dim_y)
        num_cells_z = round((snapped_max_coord.z - snapped_min_coord.z) / cell_dim_z)

        print(f"Grid Cells: X={num_cells_x}, Y={num_cells_y}, Z={num_cells_z}")

        # 4. Iterate and Slice
        for ix in range(num_cells_x):
            for iy in range(num_cells_y):
                for iz in range(num_cells_z):
                    current_cell_min_x = snapped_min_coord.x + (ix * cell_dim_x)
                    current_cell_min_y = snapped_min_coord.y + (iy * cell_dim_y)
                    current_cell_min_z = snapped_min_coord.z + (iz * cell_dim_z)

                    cell_center_x = current_cell_min_x + (cell_dim_x / 2.0)
                    cell_center_y = current_cell_min_y + (cell_dim_y / 2.0)
                    cell_center_z = current_cell_min_z + (cell_dim_z / 2.0)

                    cell_center_world = Vector((cell_center_x, cell_center_y, cell_center_z))
                    cell_dimensions_vec = Vector((cell_dim_x, cell_dim_y, cell_dim_z))

                    if create_guides and guide_collection:  # Use the scene property
                        self.create_snapped_guide_cube(
                            Vector((current_cell_min_x, current_cell_min_y, current_cell_min_z)),
                            Vector((current_cell_min_x + cell_dim_x, current_cell_min_y + cell_dim_y,
                                    current_cell_min_z + cell_dim_z)),
                            ix, iy, iz, guide_collection
                        )

                    component = self._create_boolean_component_for_snapped_grid(
                        context,
                        obj,  # The original mesh to slice
                        cell_center_world,
                        cell_dimensions_vec,
                        ix, iy, iz,
                        slice_collection,
                        min_verts_threshold  # Use the scene property
                    )

                    if component:
                        component_count += 1

        self.report({'INFO'}, f"Snapped Slice: Created {component_count} components.")
        return {'FINISHED'}

    # --- Helper for Guide Cube Creation (specific to this operator) ---
    def create_snapped_guide_cube(self, cell_min_world, cell_max_world, x, y, z, guide_collection_ref):
        if not guide_collection_ref: return

        cube_center_world = (cell_min_world + cell_max_world) * 0.5
        cube_dimensions_world = cell_max_world - cell_min_world

        bpy.ops.mesh.primitive_cube_add(location=cube_center_world, scale=(1, 1, 1))
        guide_obj = bpy.context.active_object
        guide_obj.name = f"SnappedGuide_{x}_{y}_{z}"
        guide_obj.scale = cube_dimensions_world * 0.5
        guide_obj.display_type = 'WIRE'
        guide_obj.hide_render = True

        if guide_obj.name in bpy.context.scene.collection.objects:
            bpy.context.scene.collection.objects.unlink(guide_obj)
        if guide_obj.name not in guide_collection_ref.objects:
            guide_collection_ref.objects.link(guide_obj)

    # --- Boolean Component Creation (Adapted/Refactored) ---
    # This needs to be the core boolean logic, similar to your `create_cube_component_boolean`
    # but perhaps slightly simplified or made more generic if you plan to reuse it.
    # I'm prefixing with `_` to indicate it's an internal helper for this operator.
    def _create_boolean_component_for_snapped_grid(self, context, original_input_obj,
                                                   cutter_cube_center_world, cutter_cube_dimensions_world,
                                                   grid_x, grid_y, grid_z, target_collection,
                                                   min_verts_threshold):
        original_active = context.view_layer.objects.active
        original_mode = context.mode
        if context.mode != 'OBJECT': bpy.ops.object.mode_set(mode='OBJECT')

        bool_cutter_obj = None
        duplicated_input_obj = None  # This will be the boolean result
        component_created = False

        try:
            # 1. Create the Boolean Cutter Cube
            bpy.ops.mesh.primitive_cube_add(location=cutter_cube_center_world, scale=(1, 1, 1))
            bool_cutter_obj = context.active_object
            bool_cutter_obj.name = f"Cutter_{grid_x}_{grid_y}_{grid_z}"
            bool_cutter_obj.scale = cutter_cube_dimensions_world * 0.5

            # 2. Duplicate the Original Input Mesh
            bpy.ops.object.select_all(action='DESELECT')
            original_input_obj.select_set(True)
            context.view_layer.objects.active = original_input_obj
            bpy.ops.object.duplicate_move(OBJECT_OT_duplicate={"linked": False, "mode": 'TRANSLATION'})
            duplicated_input_obj = context.active_object
            duplicated_input_obj.name = f"TempIntersect_{grid_x}_{grid_y}_{grid_z}"

            if duplicated_input_obj.name not in context.scene.collection.objects:  # Ensure linked for ops
                context.scene.collection.objects.link(duplicated_input_obj)

            # 3. Apply Boolean INTERSECT Modifier
            context.view_layer.objects.active = duplicated_input_obj
            mod = duplicated_input_obj.modifiers.new(name="SnappedSliceBool", type='BOOLEAN')
            mod.operation = 'INTERSECT'
            mod.object = bool_cutter_obj
            mod.solver = 'EXACT'  # Or 'FAST'

            bpy.ops.object.modifier_apply(modifier="SnappedSliceBool")

            # 4. Check Result and Finalize
            if len(duplicated_input_obj.data.vertices) >= min_verts_threshold:
                # Optional: remove doubles
                context.view_layer.objects.active = duplicated_input_obj
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.mesh.select_all(action='SELECT')
                bpy.ops.mesh.remove_doubles(threshold=0.0001)
                bpy.ops.object.mode_set(mode='OBJECT')

                if len(duplicated_input_obj.data.vertices) >= min_verts_threshold:
                    duplicated_input_obj.name = f"WFC_SnappedComponent_{grid_x}_{grid_y}_{grid_z}"
                    duplicated_input_obj["wfc_grid_indices"] = (grid_x, grid_y, grid_z)  # Store grid pos

                    if duplicated_input_obj.name in context.scene.collection.objects:
                        context.scene.collection.objects.unlink(duplicated_input_obj)
                    if duplicated_input_obj.name not in target_collection.objects:
                        target_collection.objects.link(duplicated_input_obj)

                    component_created = True
                    bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)  # Success, remove cutter
                    bool_cutter_obj = None
                    return duplicated_input_obj  # Return the successful component

            # If component not created or not enough verts
            if not component_created:
                print(
                    f"Cell {grid_x},{grid_y},{grid_z}: Boolean result too small ({len(duplicated_input_obj.data.vertices)} verts) or failed.")


        except RuntimeError as e:
            print(f"RuntimeError slicing cell {grid_x},{grid_y},{grid_z}: {e}")
        except Exception as e:
            print(f"Error slicing cell {grid_x},{grid_y},{grid_z}: {e}")
        finally:
            # Cleanup
            if bool_cutter_obj:
                bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)
            if duplicated_input_obj and not component_created:  # If it's not the final component, remove it
                bpy.data.objects.remove(duplicated_input_obj, do_unlink=True)

            context.view_layer.objects.active = original_active
            if context.mode != original_mode: bpy.ops.object.mode_set(mode=original_mode)

        return None  # Failed to create component


# You'll also need to define the print_progress function if it's not already defined
def print_progress(processed, total, x, y, z):
    """Print progress information"""
    percentage = (processed / total) * 100 if total > 0 else 0
    print(f"Processing: {processed}/{total} ({percentage:.2f}%) - Current Cell: [{x},{y},{z}]")


def print_progress(processed_count, total_count, ix, iy, iz):
    """Prints progress to the Blender System Console."""
    if total_count > 0:
        percent_complete = (processed_count / total_count) * 100
        # Using \r to overwrite the previous line in the console (works in some terminals)
        # Blender's console might not fully support \r as well as a standard terminal.
        # os.system('cls') or os.system('clear') are too heavy.
        # For Blender, simple print is often best.
        print(f"Processing: {processed_count}/{total_count} ({percent_complete:.2f}%) - Current Cell: [{ix},{iy},{iz}]")
    else:
        print(f"Processing cell [{ix},{iy},{iz}] (Total not yet finalized or zero)")


class WFC_OT_slice_mesh_snapped_clearMesh(Operator):
    bl_idname = "mesh.wfc_slice_mesh_snapped_clear_mesh"
    bl_label = "Slice Mesh (Snapped Grid - Modal)_clearMesh"
    bl_options = {'REGISTER', 'UNDO'}

    # --- Internal state for the modal operator ---
    _timer = None
    _input_obj_name = None
    _input_obj_original_hide_select = False  # Store original hide_select state
    _original_mesh_backup = None  # Store mesh data backup
    _snapped_min_coord = None
    _snapped_max_coord = None
    _cell_dim_x = 0.0
    _cell_dim_y = 0.0
    _cell_dim_z = 0.0
    _num_cells_x = 0
    _num_cells_y = 0
    _num_cells_z = 0
    _current_ix = 0
    _current_iy = 0
    _current_iz = 0
    _component_count = 0
    _total_cells = 0
    _processed_cells = 0
    _slice_collection = None
    _guide_collection = None
    _scene_settings = {}

    def modal(self, context, event):
        if event.type == 'ESC' or not self._input_obj_name or self._input_obj_name not in bpy.data.objects:
            self.report({'INFO'}, "Slicing cancelled or input object removed.")
            return self.finish(context)

        if event.type == 'TIMER':
            if self._timer is None:
                return {'FINISHED'}

            if self._current_ix >= self._num_cells_x:
                self.report({'INFO'},
                            f"Finished slicing. Created {self._component_count} components from {self._processed_cells} processed cells.")
                return self.finish(context)

            # Process one cell
            cell_center_world, cell_dimensions_vec = self.calculate_current_cell_props()
            self.print_progress(self._processed_cells, self._total_cells, self._current_ix, self._current_iy,
                                self._current_iz)

            # Guide Cube Creation
            if self._scene_settings['create_guides'] and self._guide_collection:
                self.create_snapped_guide_cube(
                    cell_center_world - cell_dimensions_vec * 0.5,
                    cell_center_world + cell_dimensions_vec * 0.5,
                    self._current_ix, self._current_iy, self._current_iz, self._guide_collection
                )

            # Boolean Component Creation
            input_obj = bpy.data.objects.get(self._input_obj_name)
            if input_obj:
                component = self._create_boolean_component_for_snapped_grid(
                    context, input_obj, cell_center_world, cell_dimensions_vec,
                    self._current_ix, self._current_iy, self._current_iz,
                    self._slice_collection, self._scene_settings['min_verts_threshold']
                )
                if component:
                    self._component_count += 1
            else:
                print(
                    f"Skipping cell {self._current_ix},{self._current_iy},{self._current_iz} as input object '{self._input_obj_name}' is no longer valid.")

            self._processed_cells += 1

            # Advance to next cell
            self._current_iz += 1
            if self._current_iz >= self._num_cells_z:
                self._current_iz = 0
                self._current_iy += 1
                if self._current_iy >= self._num_cells_y:
                    self._current_iy = 0
                    self._current_ix += 1

        return {'PASS_THROUGH'}

    def finish(self, context):
        if self._timer:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None

        # Restore the input object's original hide_select state safely
        if self._input_obj_name and self._input_obj_name in bpy.data.objects:
            input_obj = bpy.data.objects[self._input_obj_name]
            input_obj.hide_select = self._input_obj_original_hide_select
            print(f"Successfully restored original object: {self._input_obj_name}")

        return {'FINISHED'}

    def calculate_current_cell_props(self):
        current_cell_min_x = self._snapped_min_coord.x + (self._current_ix * self._cell_dim_x)
        current_cell_min_y = self._snapped_min_coord.y + (self._current_iy * self._cell_dim_y)
        current_cell_min_z = self._snapped_min_coord.z + (self._current_iz * self._cell_dim_z)

        cell_center_x = current_cell_min_x + (self._cell_dim_x / 2.0)
        cell_center_y = current_cell_min_y + (self._cell_dim_y / 2.0)
        cell_center_z = current_cell_min_z + (self._cell_dim_z / 2.0)

        cell_center_world = Vector((cell_center_x, cell_center_y, cell_center_z))
        cell_dimensions_vec = Vector((self._cell_dim_x, self._cell_dim_y, self._cell_dim_z))
        return cell_center_world, cell_dimensions_vec

    def print_progress(self, processed, total, x, y, z):
        percentage = (processed / total) * 100 if total > 0 else 0
        print(f"Processing: {processed}/{total} ({percentage:.2f}%) - Current Cell: [{x},{y},{z}]")

    def invoke(self, context, event):
        input_obj = context.active_object
        if not input_obj or input_obj.type != 'MESH':
            self.report({'ERROR'}, "Please select a mesh object")
            return {'CANCELLED'}

        self._input_obj_name = input_obj.name
        self._input_obj_original_hide_select = input_obj.hide_select

        # Clean and prepare the mesh - FIXED VERSION (gentler cleaning)
        if not self._prepare_mesh_for_boolean(context, input_obj):
            self.report({'ERROR'}, "Failed to prepare mesh for boolean operations")
            return {'CANCELLED'}

        # Store scene settings
        self._scene_settings['cell_size_vec'] = context.scene.wfc_snapped_cell_size.copy()
        self._scene_settings['min_verts_threshold'] = context.scene.wfc_snapped_min_vertex_threshold
        self._scene_settings['create_guides'] = context.scene.wfc_snapped_create_guide_cubes

        print(f"Initializing Snapped Grid Slicing for: {input_obj.name}")
        bpy.context.view_layer.update()

        # Calculate bounds and grid
        bbox_corners_world = [input_obj.matrix_world @ Vector(corner) for corner in input_obj.bound_box]
        original_min_world = Vector((min(v.x for v in bbox_corners_world),
                                     min(v.y for v in bbox_corners_world),
                                     min(v.z for v in bbox_corners_world)))
        original_max_world = Vector((max(v.x for v in bbox_corners_world),
                                     max(v.y for v in bbox_corners_world),
                                     max(v.z for v in bbox_corners_world)))

        self._cell_dim_x = self._scene_settings['cell_size_vec'][0]
        self._cell_dim_y = self._scene_settings['cell_size_vec'][1]
        self._cell_dim_z = self._scene_settings['cell_size_vec'][2]

        if self._cell_dim_x <= 0 or self._cell_dim_y <= 0 or self._cell_dim_z <= 0:
            self.report({'ERROR'}, "Cell dimensions must be positive.")
            return {'CANCELLED'}

        # Calculate snapped grid bounds
        self._snapped_min_coord = Vector((
            math.floor(original_min_world.x / self._cell_dim_x) * self._cell_dim_x,
            math.floor(original_min_world.y / self._cell_dim_y) * self._cell_dim_y,
            math.floor(original_min_world.z / self._cell_dim_z) * self._cell_dim_z
        ))

        snapped_max_x = math.ceil(original_max_world.x / self._cell_dim_x) * self._cell_dim_x
        snapped_max_y = math.ceil(original_max_world.y / self._cell_dim_y) * self._cell_dim_y
        snapped_max_z = math.ceil(original_max_world.z / self._cell_dim_z) * self._cell_dim_z

        if snapped_max_x <= self._snapped_min_coord.x: snapped_max_x = self._snapped_min_coord.x + self._cell_dim_x
        if snapped_max_y <= self._snapped_min_coord.y: snapped_max_y = self._snapped_min_coord.y + self._cell_dim_y
        if snapped_max_z <= self._snapped_min_coord.z: snapped_max_z = self._snapped_min_coord.z + self._cell_dim_z
        self._snapped_max_coord = Vector((snapped_max_x, snapped_max_y, snapped_max_z))

        # Setup collections
        self._setup_collections(context, input_obj.name)

        # Calculate grid dimensions
        self._num_cells_x = round((self._snapped_max_coord.x - self._snapped_min_coord.x) / self._cell_dim_x)
        self._num_cells_y = round((self._snapped_max_coord.y - self._snapped_min_coord.y) / self._cell_dim_y)
        self._num_cells_z = round((self._snapped_max_coord.z - self._snapped_min_coord.z) / self._cell_dim_z)

        self._total_cells = self._num_cells_x * self._num_cells_y * self._num_cells_z
        if self._total_cells == 0:
            self.report({'ERROR'}, "Calculated total cells is zero. Check object size and cell dimensions.")
            return {'CANCELLED'}

        print(
            f"Grid dimensions: {self._num_cells_x} x {self._num_cells_y} x {self._num_cells_z} = {self._total_cells} cells")
        print(f"Cell size: {self._cell_dim_x:.3f} x {self._cell_dim_y:.3f} x {self._cell_dim_z:.3f}")

        # Initialize counters
        self._current_ix = 0
        self._current_iy = 0
        self._current_iz = 0
        self._component_count = 0
        self._processed_cells = 0

        # Don't lock the input object (this was also causing issues)
        # input_obj.hide_select = True  # REMOVED - keeping object accessible

        # Start modal
        context.window_manager.modal_handler_add(self)
        self._timer = context.window_manager.event_timer_add(0.01, window=context.window)

        return {'RUNNING_MODAL'}

    def _prepare_mesh_for_boolean(self, context, obj):
        """Clean and prepare mesh for boolean operations - GENTLER VERSION"""
        print(f"Preparing mesh '{obj.name}' for boolean operations...")

        # Store original active object and mode
        original_active = context.view_layer.objects.active
        original_mode = context.mode

        try:
            # Select and activate the object
            bpy.ops.object.select_all(action='DESELECT')
            obj.select_set(True)
            context.view_layer.objects.active = obj

            # Ensure we're in object mode
            if context.mode != 'OBJECT':
                bpy.ops.object.mode_set(mode='OBJECT')

            # Apply transforms only if they're not already applied
            has_transforms = (
                    obj.location != Vector((0, 0, 0)) or
                    obj.rotation_euler != Vector((0, 0, 0)) or
                    obj.scale != Vector((1, 1, 1))
            )

            if has_transforms:
                print("Applying transforms...")
                bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

            # Minimal mesh cleanup - only if necessary
            initial_vert_count = len(obj.data.vertices)

            # Enter edit mode for gentle cleanup
            bpy.ops.object.mode_set(mode='EDIT')
            bpy.ops.mesh.select_all(action='SELECT')

            # Only do essential cleanup
            # Remove doubles with a very small threshold (only true duplicates)
            removed_doubles = bpy.ops.mesh.remove_doubles(threshold=0.00001)

            # Only remove loose geometry if it actually exists
            if removed_doubles or any(len(poly.vertices) < 3 for poly in obj.data.polygons):
                bpy.ops.mesh.delete_loose()

            # Only recalculate normals (don't fill holes - too aggressive)
            bpy.ops.mesh.normals_make_consistent(inside=False)

            # Exit edit mode
            bpy.ops.object.mode_set(mode='OBJECT')

            final_vert_count = len(obj.data.vertices)
            print(
                f"Mesh preparation complete. Vertices: {initial_vert_count} -> {final_vert_count}, Faces: {len(obj.data.polygons)}")

            # Verify we still have a valid mesh
            if final_vert_count == 0:
                print("ERROR: Mesh cleanup removed all geometry!")
                return False

            return True

        except Exception as e:
            print(f"Error preparing mesh: {e}")
            return False
        finally:
            # Restore original context
            if original_active and original_active.name in bpy.data.objects:
                context.view_layer.objects.active = original_active
            if context.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except:
                    pass

    def _setup_collections(self, context, obj_name):
        """Setup collections for slices and guides"""
        slice_collection_name = f"{obj_name}_WFC_SnappedSlices"
        guide_collection_name = f"{obj_name}_WFC_SnappedGuides"

        # Clean up existing collections
        for coll_name in [slice_collection_name, guide_collection_name]:
            if coll_name in bpy.data.collections:
                existing_coll = bpy.data.collections[coll_name]
                for ob_in_coll in list(existing_coll.objects):
                    bpy.data.objects.remove(ob_in_coll, do_unlink=True)
                bpy.data.collections.remove(existing_coll)

        self._slice_collection = bpy.data.collections.new(slice_collection_name)
        context.scene.collection.children.link(self._slice_collection)

        if self._scene_settings['create_guides']:
            self._guide_collection = bpy.data.collections.new(guide_collection_name)
            context.scene.collection.children.link(self._guide_collection)

    def create_snapped_guide_cube(self, cell_min_world, cell_max_world, x, y, z, guide_collection_ref):
        if not guide_collection_ref:
            return

        cube_center_world = (cell_min_world + cell_max_world) * 0.5
        cube_dimensions_world = cell_max_world - cell_min_world

        # Store current context
        original_active = bpy.context.active_object
        original_selection = bpy.context.selected_objects.copy()

        bpy.ops.mesh.primitive_cube_add(location=cube_center_world, scale=(1, 1, 1))
        guide_obj = bpy.context.active_object
        guide_obj.name = f"SnappedGuide_{x}_{y}_{z}"
        guide_obj.scale = cube_dimensions_world * 0.5
        guide_obj.display_type = 'WIRE'
        guide_obj.hide_render = True

        if guide_obj.name in bpy.context.scene.collection.objects:
            bpy.context.scene.collection.objects.unlink(guide_obj)
        if guide_obj.name not in guide_collection_ref.objects:
            guide_collection_ref.objects.link(guide_obj)

        # Restore context
        if original_active and original_active.name in bpy.data.objects:
            bpy.context.view_layer.objects.active = original_active
        bpy.ops.object.select_all(action='DESELECT')
        for obj in original_selection:
            if obj and obj.name in bpy.data.objects:
                obj.select_set(True)

    def _create_boolean_component_for_snapped_grid(self, context, passed_original_obj,
                                                   cutter_cube_center_world, cutter_cube_dimensions_world,
                                                   grid_x, grid_y, grid_z, target_collection,
                                                   min_verts_threshold):

        func_call_initial_active = context.view_layer.objects.active
        func_call_initial_active_name = func_call_initial_active.name if func_call_initial_active else None
        func_call_initial_mode = context.mode

        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        bool_cutter_obj = None
        object_to_be_modified = None
        component_created = False

        print(f"--- Processing cell [{grid_x},{grid_y},{grid_z}] ---")

        if not passed_original_obj or passed_original_obj.name not in bpy.data.objects:
            print(f"Original object no longer valid for cell [{grid_x},{grid_y},{grid_z}]")
            self._restore_context(context, func_call_initial_active_name, func_call_initial_mode)
            return None

        try:
            # 1. Create Boolean Cutter with slight overlap to ensure clean cuts
            overlap = 0.001  # Small overlap to prevent precision issues
            adjusted_dimensions = cutter_cube_dimensions_world + Vector((overlap, overlap, overlap))

            bpy.ops.mesh.primitive_cube_add(location=cutter_cube_center_world, scale=(1, 1, 1))
            bool_cutter_obj = context.active_object
            bool_cutter_obj.name = f"Cutter_{grid_x}_{grid_y}_{grid_z}"
            bool_cutter_obj.scale = adjusted_dimensions * 0.5

            # 2. Create a clean duplicate
            bpy.ops.object.select_all(action='DESELECT')
            passed_original_obj.select_set(True)
            context.view_layer.objects.active = passed_original_obj

            # Use linked=False to ensure a complete copy
            bpy.ops.object.duplicate(linked=False)
            object_to_be_modified = context.active_object
            object_to_be_modified.name = f"TempIntersect_{grid_x}_{grid_y}_{grid_z}"

            # Ensure duplicate is properly linked
            if object_to_be_modified.name not in context.scene.collection.objects:
                context.scene.collection.objects.link(object_to_be_modified)

            # 3. Apply Boolean with multiple solver attempts
            bpy.ops.object.select_all(action='DESELECT')
            object_to_be_modified.select_set(True)
            context.view_layer.objects.active = object_to_be_modified

            # Update scene before boolean operation
            bpy.context.view_layer.update()

            success = False
            for solver in ['EXACT', 'FAST']:
                try:
                    print(f"Attempting boolean with {solver} solver...")

                    # Remove any existing boolean modifiers
                    for mod in object_to_be_modified.modifiers:
                        if mod.type == 'BOOLEAN':
                            object_to_be_modified.modifiers.remove(mod)

                    # Create new boolean modifier
                    mod = object_to_be_modified.modifiers.new(name="SnappedSliceBool", type='BOOLEAN')
                    mod.operation = 'INTERSECT'
                    mod.object = bool_cutter_obj
                    mod.solver = solver
                    mod.use_self = True

                    # Apply the modifier
                    bpy.ops.object.modifier_apply(modifier="SnappedSliceBool")

                    # Check if we got valid geometry
                    if len(object_to_be_modified.data.vertices) > 0:
                        success = True
                        print(
                            f"Boolean successful with {solver} solver: {len(object_to_be_modified.data.vertices)} vertices")
                        break
                    else:
                        print(f"Boolean with {solver} solver resulted in empty geometry")

                except Exception as e:
                    print(f"Boolean failed with {solver} solver: {e}")
                    continue

            if not success:
                print(f"All boolean attempts failed for cell [{grid_x},{grid_y},{grid_z}]")
                return None

            # 4. Clean up and validate result
            if len(object_to_be_modified.data.vertices) >= min_verts_threshold:
                # Gentle cleanup - only remove true duplicates
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.mesh.select_all(action='SELECT')
                bpy.ops.mesh.remove_doubles(threshold=0.00001)  # Smaller threshold
                bpy.ops.mesh.delete_loose()
                bpy.ops.object.mode_set(mode='OBJECT')

                # Final validation
                if len(object_to_be_modified.data.vertices) >= min_verts_threshold:
                    # Finalize component
                    object_to_be_modified.name = f"WFC_SnappedComponent_{grid_x}_{grid_y}_{grid_z}"
                    object_to_be_modified["wfc_grid_indices"] = (grid_x, grid_y, grid_z)

                    # Move to target collection
                    if object_to_be_modified.name in context.scene.collection.objects:
                        context.scene.collection.objects.unlink(object_to_be_modified)
                    if object_to_be_modified.name not in target_collection.objects:
                        target_collection.objects.link(object_to_be_modified)

                    component_created = True
                    print(
                        f"Successfully created component: {object_to_be_modified.name} ({len(object_to_be_modified.data.vertices)} verts)")

                    # Clean up cutter
                    if bool_cutter_obj and bool_cutter_obj.name in bpy.data.objects:
                        bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)
                        bool_cutter_obj = None

                    self._restore_context(context, func_call_initial_active_name, func_call_initial_mode)
                    return object_to_be_modified

            print(
                f"Cell [{grid_x},{grid_y},{grid_z}]: Result too small ({len(object_to_be_modified.data.vertices)} verts)")

        except Exception as e:
            print(f"Error processing cell [{grid_x},{grid_y},{grid_z}]: {e}")
        finally:
            # Cleanup
            if bool_cutter_obj and bool_cutter_obj.name in bpy.data.objects:
                bpy.data.objects.remove(bool_cutter_obj, do_unlink=True)

            if object_to_be_modified and not component_created and object_to_be_modified.name in bpy.data.objects:
                bpy.data.objects.remove(object_to_be_modified, do_unlink=True)

            self._restore_context(context, func_call_initial_active_name, func_call_initial_mode)

        return None

    def _restore_context(self, context, original_active_name, original_mode):
        """Safely restore the original context state"""
        try:
            if original_active_name and original_active_name in bpy.data.objects:
                context.view_layer.objects.active = bpy.data.objects[original_active_name]
            elif bpy.data.objects:
                context.view_layer.objects.active = bpy.data.objects[0]
            else:
                context.view_layer.objects.active = None

            if context.view_layer.objects.active and context.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except RuntimeError:
                    if context.mode != 'OBJECT':
                        bpy.ops.object.mode_set(mode='OBJECT')
        except Exception as e:
            print(f"Warning: Could not fully restore context: {e}")


class WFC_OT_analyze_connections(Operator):
    """Analyze connections between WFC components based on grid adjacency"""
    bl_idname = "mesh.wfc_analyze_connections"
    bl_label = "Analyze WFC Component Connections"
    bl_options = {'REGISTER', 'UNDO'}

    target_collection_name_prefix: StringProperty(  # Corrected: bpy.props.StringProperty
        name="Target Collection Prefix",
        description="Prefix of the collection containing WFC slices (e.g., 'ObjectName_WFC_SnappedSlices')",
        default=""
    )

    @classmethod
    def poll(cls, context):
        for coll in bpy.data.collections:
            if "_WFC_SnappedSlices" in coll.name:
                return True
        return False

    def invoke(self, context, event):
        if not self.target_collection_name_prefix:
            active_obj_name = context.active_object.name if context.active_object else "Default"
            potential_coll_name = f"{active_obj_name}_WFC_SnappedSlices"
            if potential_coll_name in bpy.data.collections:
                self.target_collection_name_prefix = active_obj_name
                print(f"Auto-detected prefix: {self.target_collection_name_prefix}")
            else:
                for coll_name in bpy.data.collections.keys():
                    if "_WFC_SnappedSlices" in coll_name:
                        self.target_collection_name_prefix = coll_name.replace("_WFC_SnappedSlices", "")
                        print(f"Found a slice collection with prefix: {self.target_collection_name_prefix}")
                        break
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        if not self.target_collection_name_prefix:
            self.report({'ERROR'}, "No target collection prefix specified and auto-detection failed.")
            return {'CANCELLED'}

        collection_name = f"{self.target_collection_name_prefix}_WFC_SnappedSlices"
        if collection_name not in bpy.data.collections:
            self.report({'ERROR'}, f"Collection '{collection_name}' not found.")
            return {'CANCELLED'}

        wfc_collection = bpy.data.collections[collection_name]
        components = {}

        print(f"Analyzing components in collection: {wfc_collection.name}")

        for obj in wfc_collection.objects:
            if "wfc_grid_indices" in obj:
                grid_indices = tuple(obj["wfc_grid_indices"])
                components[grid_indices] = obj.name
                for prop_name in ["conn_PX", "conn_NX", "conn_PY", "conn_NY", "conn_PZ", "conn_NZ"]:
                    if prop_name in obj:
                        del obj[prop_name]
            else:
                print(f"Warning: Object {obj.name} in slice collection lacks 'wfc_grid_indices'. Skipping.")

        if not components:
            self.report({'WARNING'}, "No components with 'wfc_grid_indices' found in the collection.")
            return {'CANCELLED'}

        print(f"Found {len(components)} components to analyze.")
        connection_data_for_export = {}

        for grid_idx, obj_name in components.items():
            obj = bpy.data.objects.get(obj_name)
            if not obj: continue

            ix, iy, iz = grid_idx
            obj_connections = {
                "grid_pos": [ix, iy, iz],
                "connections": {
                    "PX": None, "NX": None, "PY": None, "NY": None, "PZ": None, "NZ": None
                }
            }

            # Neighbors
            neighbors_offsets = {
                "PX": (1, 0, 0), "NX": (-1, 0, 0),
                "PY": (0, 1, 0), "NY": (0, -1, 0),
                "PZ": (0, 0, 1), "NZ": (0, 0, -1)
            }

            for conn_key, offset in neighbors_offsets.items():
                neighbor_idx = (ix + offset[0], iy + offset[1], iz + offset[2])
                if neighbor_idx in components:
                    obj[f"conn_{conn_key}"] = components[neighbor_idx]
                    obj_connections["connections"][conn_key] = components[neighbor_idx]

            connection_data_for_export[obj_name] = obj_connections
            # print(f"Analyzed connections for {obj.name} at {grid_idx}") # Less verbose

        output_path = bpy.path.abspath(f"//wfc_connections_{self.target_collection_name_prefix}.json")
        try:
            with open(output_path, 'w') as f:
                json.dump(connection_data_for_export, f, indent=4)
            self.report({'INFO'}, f"Connections analyzed and saved to {output_path}")
            print(f"JSON export successful to: {output_path}")
        except ImportError:
            self.report({'WARNING'}, "Could not import json module. Data not exported to file.")
        except Exception as e:
            self.report({'ERROR'}, f"Failed to write JSON file: {e}")
            print(f"Error writing JSON: {e}")
        return {'FINISHED'}


class WFC_OT_reconstruct_from_json(Operator):
    """Reconstruct a mesh assembly from a WFC connection JSON file"""
    bl_idname = "mesh.wfc_reconstruct_from_json"
    bl_label = "Reconstruct from WFC JSON"
    bl_options = {'REGISTER', 'UNDO'}

    filepath: StringProperty(
        name="JSON File Path",
        description="Path to the WFC connections JSON file",
        subtype='FILE_PATH',
    )

    @classmethod
    def poll(cls, context):
        return True

    def invoke(self, context, event):
        if not self.filepath and hasattr(context.scene, 'wfc_last_json_path'):
            self.filepath = context.scene.wfc_last_json_path

        scene = context.scene
        if not scene.wfc_rec_source_collection_name and context.active_object:
            obj_name_part = context.active_object.name.split('.')[0]
            potential_coll_name = f"{obj_name_part}_WFC_SnappedSlices"
            if potential_coll_name in bpy.data.collections:
                scene.wfc_rec_source_collection_name = potential_coll_name

        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        if not self.filepath:
            self.report({'ERROR'}, "No JSON file path specified.")
            return {'CANCELLED'}

        scene = context.scene  # Get scene for properties
        source_collection_name = scene.wfc_rec_source_collection_name
        cell_size_for_placement = scene.wfc_rec_cell_size  # Use the scene property
        join_components = scene.wfc_rec_join_components
        cleanup_originals = scene.wfc_rec_cleanup_originals
        reconstructed_object_name = scene.wfc_rec_reconstructed_object_name
        auto_solidify = scene.wfc_rec_auto_solidify  # Get new property

        try:
            with open(self.filepath, 'r') as f:
                connection_data = json.load(f)
        except FileNotFoundError:
            self.report({'ERROR'}, f"JSON file not found: {self.filepath}")
            return {'CANCELLED'}
        except json.JSONDecodeError:
            self.report({'ERROR'}, f"Error decoding JSON file: {self.filepath}")
            return {'CANCELLED'}
        except Exception as e:
            self.report({'ERROR'}, f"Error reading JSON file: {e}")
            return {'CANCELLED'}

        if not connection_data:
            self.report({'WARNING'}, "JSON file is empty or contains no data.")
            return {'CANCELLED'}

        context.scene.wfc_last_json_path = self.filepath

        source_objects = {}
        if source_collection_name and source_collection_name in bpy.data.collections:
            source_coll = bpy.data.collections[source_collection_name]
            for obj in source_coll.objects:
                source_objects[obj.name] = obj
            print(f"Using components from collection: {source_collection_name}")
        else:
            if source_collection_name:
                self.report({'WARNING'},
                            f"Source collection '{source_collection_name}' not found. Searching all scene objects.")
            for obj in bpy.data.objects:
                if obj.type == 'MESH':
                    source_objects[obj.name] = obj
            print(
                f"No valid source collection specified or found. Using all mesh objects in scene ({len(source_objects)} found).")

        placed_components = []
        objects_to_select_for_join = []

        reconstruction_collection_name = f"{reconstructed_object_name}_Parts"
        if reconstruction_collection_name in bpy.data.collections:
            existing_recon_coll = bpy.data.collections[reconstruction_collection_name]
            for obj_in_coll in list(existing_recon_coll.objects):
                bpy.data.objects.remove(obj_in_coll, do_unlink=True)
        else:
            existing_recon_coll = bpy.data.collections.new(reconstruction_collection_name)
            context.scene.collection.children.link(existing_recon_coll)

        bpy.ops.object.select_all(action='DESELECT')

        for obj_name_in_json, data in connection_data.items():
            original_component_obj = source_objects.get(obj_name_in_json)

            if not original_component_obj:
                self.report({'WARNING'},
                            f"Component mesh '{obj_name_in_json}' from JSON not found. Skipping.")
                continue

            grid_pos = data.get("grid_pos")
            if not grid_pos or len(grid_pos) != 3:
                self.report({'WARNING'}, f"Invalid or missing 'grid_pos' for '{obj_name_in_json}'. Skipping.")
                continue

            new_obj = original_component_obj.copy()
            new_obj.data = original_component_obj.data.copy()
            new_obj.name = f"Placed_{obj_name_in_json}"

            existing_recon_coll.objects.link(new_obj)
            for coll in list(new_obj.users_collection):
                if coll != existing_recon_coll:
                    coll.objects.unlink(new_obj)

            # Use cell_size_for_placement from scene properties
            world_x = grid_pos[0] * cell_size_for_placement[0]
            world_y = grid_pos[1] * cell_size_for_placement[1]
            world_z = grid_pos[2] * cell_size_for_placement[2]
            new_obj.location = Vector((world_x, world_y, world_z))

            print(
                f"Placed '{new_obj.name}' at grid {grid_pos} -> world {new_obj.location} (cell_size: {cell_size_for_placement})")

            placed_components.append(new_obj)
            if join_components:
                # Don't select yet, will select all at once before join
                objects_to_select_for_join.append(new_obj)

        if not placed_components:
            self.report({'ERROR'}, "No components were placed.")
            if not existing_recon_coll.objects and existing_recon_coll.name in bpy.data.collections:
                bpy.data.collections.remove(existing_recon_coll)
            return {'CANCELLED'}

        reconstructed_obj = None  # Initialize
        if join_components and objects_to_select_for_join:
            if len(objects_to_select_for_join) > 0:
                bpy.ops.object.select_all(action='DESELECT')
                for obj_to_join in objects_to_select_for_join:
                    obj_to_join.select_set(True)
                context.view_layer.objects.active = objects_to_select_for_join[0]

                print(f"Joining {len(objects_to_select_for_join)} components...")
                bpy.ops.object.join()
                reconstructed_obj = context.active_object  # This is the joined object
                reconstructed_obj.name = reconstructed_object_name

                if reconstructed_obj.name in existing_recon_coll.objects:
                    existing_recon_coll.objects.unlink(reconstructed_obj)
                if reconstructed_obj.name not in context.scene.collection.objects:
                    context.scene.collection.objects.link(reconstructed_obj)

                if not existing_recon_coll.objects and existing_recon_coll.name in bpy.data.collections:
                    bpy.data.collections.remove(existing_recon_coll)

                # <<< MODIFIED SECTION FOR SOLIDIFICATION >>>
                # Check cell_size_for_placement and auto_solidify flag
                is_zero_cell_size = all(abs(size) < 0.0001 for size in cell_size_for_placement)

                if auto_solidify and is_zero_cell_size:
                    self.report({'INFO'},
                                f"Cell size {cell_size_for_placement} is effectively zero. Attempting to solidify '{reconstructed_obj.name}'.")
                    try:
                        # solidify_joined_mesh expects obj as active
                        bpy.ops.object.select_all(action='DESELECT')
                        reconstructed_obj.select_set(True)
                        context.view_layer.objects.active = reconstructed_obj

                        if solidify_joined_mesh(reconstructed_obj, context):
                            self.report({'INFO'}, "Solidification successful.")
                        else:
                            self.report({'WARNING'},
                                        "Solidification reported failure but may have partially completed.")
                    except Exception as e:
                        self.report({'ERROR'},
                                    f"Solidification process failed for '{reconstructed_obj.name}': {str(e)}")
                        import traceback
                        traceback.print_exc()
                elif auto_solidify and not is_zero_cell_size:
                    self.report({'INFO'},
                                f"Auto-solidify is ON, but cell size {cell_size_for_placement} is not zero. Skipping solidification.")
                # <<< END OF MODIFIED SECTION >>>

                if cleanup_originals:
                    if source_collection_name and source_collection_name in bpy.data.collections:
                        source_coll_to_hide = bpy.data.collections[source_collection_name]
                        source_coll_to_hide.hide_viewport = True
                        print(f"Hid original source collection: {source_coll_to_hide.name}")

                # Final report depends on whether solidification happened or not
                if reconstructed_obj:  # Check if join was successful
                    self.report({'INFO'},
                                f"Reconstructed and joined {len(placed_components)} components into '{reconstructed_obj.name}'.")
                else:
                    self.report({'WARNING'}, "Join operation did not result in an active object.")
            else:
                self.report({'WARNING'}, "No components to join.")
        else:  # Not joining
            self.report({'INFO'},
                        f"Reconstructed and placed {len(placed_components)} components into collection '{reconstruction_collection_name}'.")

        return {'FINISHED'}


# <<< NEW OPERATOR: MANUAL SOLIDIFY >>>
def remove_interior_faces_safe(obj, context):
    """
    Safely remove interior faces from a mesh object using Blender's built-in selection.
    Returns the number of faces removed.
    """
    if obj is None or obj.type != 'MESH':
        print("Error: Invalid object or not a mesh for remove_interior_faces_safe")
        return 0

    # Store original state
    original_mode = obj.mode  # Store mode of the specific object
    original_active_obj = context.view_layer.objects.active
    original_selected_objects = context.selected_objects[:]  # Copy selection

    removed_count = 0
    mesh_data = obj.data

    try:
        # --- Ensure Correct Context for Operations ---
        # 1. Be in OBJECT mode for global operations
        if bpy.context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        # 2. Deselect all, then select and activate ONLY the target object
        bpy.ops.object.select_all(action='DESELECT')
        obj.select_set(True)
        context.view_layer.objects.active = obj
        # --- End Context Setup ---

        initial_face_count = len(mesh_data.polygons)
        if initial_face_count == 0:
            print(f"Object '{obj.name}' has no faces to begin with.")
            return 0
        print(f"'{obj.name}': Starting interior face removal with {initial_face_count} faces.")

        # --- Perform Interior Face Selection and Deletion ---
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='DESELECT')  # Deselect all geometry in edit mode first
        bpy.ops.mesh.select_mode(type="FACE")  # Ensure face select mode

        # The key operation: Blender's interior face detection
        bpy.ops.mesh.select_interior_faces()

        # Check how many faces were selected in Edit Mode using bmesh
        bm = bmesh.from_edit_mesh(mesh_data)
        selected_faces_in_edit_mode = [f for f in bm.faces if f.select]
        selected_count = len(selected_faces_in_edit_mode)
        bmesh.update_edit_mesh(mesh_data)  # No changes made to bmesh, just reading
        # bm.free() # Not strictly necessary here as we are just reading selection

        print(f"'{obj.name}': Blender's select_interior_faces selected {selected_count} faces.")

        if selected_count > 0:
            # More conservative safety check: e.g., don't remove more than 50% of faces
            # or if the number of faces to keep is very small (e.g. < 10)
            faces_to_keep = initial_face_count - selected_count
            if selected_count < initial_face_count * 0.6 and faces_to_keep > 10:  # Keep at least 40% and more than 10 faces
                print(f"'{obj.name}': Proceeding to delete {selected_count} selected interior faces.")
                bpy.ops.mesh.delete(type='FACE')  # This deletes the selected faces in Edit Mode

                # Update removed_count after deletion
                # Go to object mode to get accurate polygon count, then back to edit if needed
                bpy.ops.object.mode_set(mode='OBJECT')
                current_face_count = len(mesh_data.polygons)
                removed_count = initial_face_count - current_face_count
                print(f"'{obj.name}': Removed {removed_count} faces. Remaining: {current_face_count}")
                # Stay in object mode after deletion
            else:
                print(
                    f"'{obj.name}': Safety check triggered. Would remove {selected_count} of {initial_face_count} faces ({(selected_count / initial_face_count * 100):.1f}%). Skipping deletion.")
                # Deselect to avoid accidental deletion if user goes into edit mode
                bpy.ops.object.mode_set(mode='EDIT')
                bpy.ops.mesh.select_all(action='DESELECT')
                bpy.ops.object.mode_set(mode='OBJECT')  # Back to Object mode
        else:
            print(f"'{obj.name}': No interior faces were selected by Blender's operator.")
            bpy.ops.object.mode_set(mode='OBJECT')  # Ensure we are back in object mode

    except Exception as e:
        print(f"Error during remove_interior_faces_safe for '{obj.name}': {e}")
        import traceback
        traceback.print_exc()
        # Attempt to safely return to Object mode if an error occurred
        if bpy.context.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except:
                pass
    finally:
        # --- Restore Original Context ---
        # 1. Ensure we are in OBJECT mode
        if bpy.context.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except:
                pass  # If it fails, not much more we can do here

        # 2. Restore original selection
        bpy.ops.object.select_all(action='DESELECT')
        for sel_obj in original_selected_objects:
            if sel_obj and sel_obj.name in bpy.data.objects:  # Check if obj still exists
                sel_obj.select_set(True)

        # 3. Restore active object and its mode (if it still exists)
        if original_active_obj and original_active_obj.name in bpy.data.objects:
            context.view_layer.objects.active = original_active_obj
            # If the target object was the active one, restore its original mode
            if obj == original_active_obj and obj.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except RuntimeError:  # Might fail if object is no longer suitable for that mode
                    if obj.mode != 'OBJECT':  # Fallback to object mode
                        try:
                            bpy.ops.object.mode_set(mode='OBJECT')
                        except:
                            pass
        elif bpy.data.objects:  # Fallback active object if original is gone
            context.view_layer.objects.active = bpy.data.objects[0]
        # --- End Context Restoration ---

    return removed_count


def cleanup_mesh_geometry(obj, context):
    """
    Perform basic cleanup operations on a mesh: merge by distance, delete loose, recalculate normals.
    """
    if obj is None or obj.type != 'MESH':
        print("Error: Invalid object or not a mesh for cleanup_mesh_geometry")
        return False

    original_mode = obj.mode
    original_active_obj = context.view_layer.objects.active
    original_selected_objects = context.selected_objects[:]

    print(f"'{obj.name}': Starting mesh cleanup...")
    try:
        if bpy.context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        obj.select_set(True)
        context.view_layer.objects.active = obj

        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')

        print(f"'{obj.name}': Merging vertices by distance...")
        bpy.ops.mesh.remove_doubles(threshold=0.0001)  # Merge coincident vertices

        print(f"'{obj.name}': Deleting loose geometry...")
        bpy.ops.mesh.delete_loose()

        print(f"'{obj.name}': Recalculating normals (outside)...")
        bpy.ops.mesh.normals_make_consistent(inside=False)

        bpy.ops.object.mode_set(mode='OBJECT')  # Back to object mode
        print(f"'{obj.name}': Mesh cleanup completed.")
        return True

    except Exception as e:
        print(f"Error during cleanup_mesh_geometry for '{obj.name}': {e}")
        import traceback
        traceback.print_exc()
        if bpy.context.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except:
                pass
        return False
    finally:
        if bpy.context.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except:
                pass
        bpy.ops.object.select_all(action='DESELECT')
        for sel_obj in original_selected_objects:
            if sel_obj and sel_obj.name in bpy.data.objects:
                sel_obj.select_set(True)
        if original_active_obj and original_active_obj.name in bpy.data.objects:
            context.view_layer.objects.active = original_active_obj
            if obj == original_active_obj and obj.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except RuntimeError:
                    if obj.mode != 'OBJECT':
                        try:
                            bpy.ops.object.mode_set(mode='OBJECT')
                        except:
                            pass
        elif bpy.data.objects:
            context.view_layer.objects.active = bpy.data.objects[0]


def _solidify_boolean_hack_pass(obj, context, margin=0.01):
    """
    Attempts to remove internal voids using a boolean intersect with an oversized cube.
    obj: The target mesh object.
    context: Blender context.
    margin: How much larger the bounding box cube should be.
    Returns True if operation was attempted, False otherwise or on error.
    """
    if obj is None or obj.type != 'MESH' or not obj.data.vertices:
        print("Boolean Hack: Invalid object, not a mesh, or no vertices.")
        return False

    print(f"Boolean Hack: Attempting on '{obj.name}'...")

    # --- Store original state for robustness ---
    original_active_obj = context.view_layer.objects.active
    original_selected_objects = context.selected_objects[:]
    # No need to store obj.mode as we expect it to be OBJECT mode here from safe_solidify_mesh

    cutter_obj = None
    success = False

    try:
        # --- Ensure correct context for obj ---
        if bpy.context.mode != 'OBJECT':  # Should already be object mode
            bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        obj.select_set(True)
        context.view_layer.objects.active = obj
        # ---

        # 1. Calculate Bounding Box and create cutter cube
        # We need world space bounding box if obj has transforms not applied
        # For simplicity, assume transforms are applied or object is at origin for this hack,
        # or apply them before calling this pass.
        # If not, we'd need: bbox_corners = [obj.matrix_world @ Vector(corner) for corner in obj.bound_box]

        # Get bbox from bmesh for precision, assuming local coords are what we want for the cutter
        bm_temp = bmesh.new()
        bm_temp.from_mesh(obj.data)
        if not bm_temp.verts:
            bm_temp.free()
            print("Boolean Hack: Object has no vertices in BMesh. Skipping.")
            return False

        min_co = Vector((float('inf'), float('inf'), float('inf')))
        max_co = Vector((float('-inf'), float('-inf'), float('-inf')))
        for v in bm_temp.verts:
            min_co = Vector(min(c1, c2) for c1, c2 in zip(min_co, v.co))
            max_co = Vector(max(c1, c2) for c1, c2 in zip(max_co, v.co))
        bm_temp.free()

        center = (min_co + max_co) / 2.0
        size = max_co - min_co

        # Add margin to ensure full coverage
        size += Vector((margin, margin, margin)) * 2  # Margin on all sides

        if any(s <= 0 for s in size):
            print(f"Boolean Hack: Calculated cutter size is invalid {size}. Skipping.")
            return False

        # Create the cutter cube at the object's location if it's transformed,
        # or at the calculated center if object is at world origin.
        # For simplicity, create cutter at world origin and move/scale it based on obj's world matrix and bbox.

        # Transform center and size to world space for the cutter
        world_center = obj.matrix_world @ center
        # Size needs more care for non-uniform scaling.
        # A simpler approach: create cube, then parent to obj, then scale, then unparent.
        # Or, more robustly, use the object's world matrix to define the cutter's transform.

        bpy.ops.mesh.primitive_cube_add(
            location=world_center,  # Place cutter at the world center of the object's bbox
            scale=(1, 1, 1)  # Initial scale
        )
        cutter_obj = context.active_object
        cutter_obj.name = ".BooleanHackCutter"

        # Scale the cutter based on the calculated 'size' in object's local space,
        # then apply object's rotation if needed, or scale in world axes.
        # This is tricky if object has non-uniform scale and rotation.
        # Simplest for now: scale cutter in its local axes to match 'size'
        cutter_obj.scale = size / 2.0  # Cube is 2 units, so scale by size/2
        # If obj is rotated, the axis-aligned bbox might not be optimal.
        # For a more robust cutter, one could use an OBB or transform a unit cube
        # by the inverse of the target object's matrix, scale it to encompass, then transform back.
        # For now, this axis-aligned bbox based cutter should work for many cases.

        cutter_obj.display_type = 'WIRE'  # Optional: make it wireframe for visual
        context.view_layer.update()  # Ensure transforms are applied

        # 2. Apply Boolean Modifier to the target object `obj`
        mod = obj.modifiers.new(name="BooleanHack", type='BOOLEAN')
        mod.operation = 'INTERSECT'
        mod.object = cutter_obj
        mod.solver = 'EXACT'  # Or 'FAST'
        # mod.use_self = True # Usually needed if object has self-intersections, can try with/without

        print(f"Boolean Hack: Applying INTERSECT with '{cutter_obj.name}' to '{obj.name}' using {mod.solver} solver.")

        initial_verts = len(obj.data.vertices)
        initial_faces = len(obj.data.polygons)

        try:
            bpy.ops.object.modifier_apply(modifier="BooleanHack")
            success = True
        except RuntimeError as e_exact:
            print(f"Boolean Hack: EXACT solver failed: {e_exact}. Trying FAST solver.")
            # Remove failed modifier attempt if it's still there
            if "BooleanHack" in obj.modifiers:
                obj.modifiers.remove(obj.modifiers["BooleanHack"])

            mod = obj.modifiers.new(name="BooleanHack", type='BOOLEAN')
            mod.operation = 'INTERSECT'
            mod.object = cutter_obj
            mod.solver = 'FAST'
            # mod.use_self = True
            try:
                bpy.ops.object.modifier_apply(modifier="BooleanHack")
                success = True
            except RuntimeError as e_fast:
                print(f"Boolean Hack: FAST solver also failed: {e_fast}")
                success = False  # Explicitly mark as failed
                # Ensure modifier is removed if it's still there after a second failure
                if "BooleanHack" in obj.modifiers:
                    obj.modifiers.remove(obj.modifiers["BooleanHack"])

        if success:
            final_verts = len(obj.data.vertices)
            final_faces = len(obj.data.polygons)
            print(
                f"Boolean Hack: Modifier applied. Verts: {initial_verts}->{final_verts}, Faces: {initial_faces}->{final_faces}")
            if final_faces == 0 and initial_faces > 0:
                print("Boolean Hack Warning: Resulted in an empty mesh! This might indicate issues.")
                # Consider an undo or not applying if it empties the mesh, but that's complex.
        else:
            print("Boolean Hack: Modifier application failed with both solvers.")


    except Exception as e:
        print(f"Boolean Hack: General error: {e}")
        import traceback
        traceback.print_exc()
        success = False
    finally:
        if cutter_obj and cutter_obj.name in bpy.data.objects:
            bpy.data.objects.remove(cutter_obj, do_unlink=True)

        # --- Restore Original Context ---
        if bpy.context.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except:
                pass
        bpy.ops.object.select_all(action='DESELECT')
        for sel_obj in original_selected_objects:
            if sel_obj and sel_obj.name in bpy.data.objects:
                try:
                    sel_obj.select_set(True)
                except ReferenceError:
                    pass
        if original_active_obj and original_active_obj.name in bpy.data.objects:
            try:
                context.view_layer.objects.active = original_active_obj
            except ReferenceError:
                pass
        elif bpy.data.objects:
            context.view_layer.objects.active = bpy.data.objects[0]
        # --- End Context Restoration ---

    return success

# Replace your existing safe_solidify_mesh function with this:
def safe_solidify_mesh(obj, context):
    """
    Main function to solidify a mesh using a multi-pass approach.
    """
    if obj is None or obj.type != 'MESH':
        print("Error: Invalid object or not a mesh for safe_solidify_mesh")
        return False

    print(f"--- Starting Hybrid Solidification for '{obj.name}' ---")

    # --- Context Setup ---
    original_mode = obj.mode
    original_active_obj = context.view_layer.objects.active
    original_selected_objects = context.selected_objects[:]
    if bpy.context.mode != 'OBJECT': bpy.ops.object.mode_set(mode='OBJECT')
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    context.view_layer.objects.active = obj

    removed_by_blender_op = 0
    removed_duplicates_bm = 0
    removed_internal_bm = 0

    # --- Pass 1: Initial Basic Cleanup ---
    print("\n[Solidify Pass 1: Initial Basic Cleanup]")
    if not cleanup_mesh_geometry(obj, context):
        print("Initial cleanup failed. Aborting solidification.")
        # Context restoration happens at the end of this function
        return False

    # --- Pass 2: Blender's Built-in Interior Face Removal ---
    print("\n[Solidify Pass 2: Blender's Interior Face Selection & Removal]")
    removed_by_blender_op = remove_interior_faces_safe(obj, context)
    print(f"Blender's operator removed {removed_by_blender_op} faces.")

    # --- Pass 2.5 (NEW): Boolean Hack Pass ---
    # This pass operates directly on the object.
    # Run this if the object still has geometry after Pass 2.
    if len(obj.data.polygons) > 0:
        print("\n[Solidify Pass 2.5: Boolean Hack for Internal Voids]")
        # Ensure object is active and selected correctly for the boolean hack
        if bpy.context.mode != 'OBJECT': bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        obj.select_set(True)
        context.view_layer.objects.active = obj

        boolean_hack_margin = 0.01  # Small margin for the cutter box
        # You could make this a property or pass it if needed
        _solidify_boolean_hack_pass(obj, context, margin=boolean_hack_margin)
        print(f"Boolean Hack pass attempted. Object face count now: {len(obj.data.polygons)}")
    else:
        print("\n[Solidify Pass 2.5: Boolean Hack SKIPPED (no faces remaining)]")

    # --- BMesh Operations Group (Pass 3, 4, 5) ---
    # Only proceed if object still has geometry
    if len(obj.data.polygons) > 0:
        print("\n[Solidify Group: BMesh Operations (Duplicates, Raycast, Fill Holes)]")
        mesh_data = obj.data
        bm = bmesh.new()
        bm.from_mesh(mesh_data)

        initial_bm_faces_before_bmesh_ops = len(bm.faces)
        print(f"Starting BMesh operations with {initial_bm_faces_before_bmesh_ops} faces in bmesh.")

        # Pass 3: Remove Exact Duplicate Faces (BMesh)
        print("  BMesh Pass 3: Removing duplicate faces...")
        removed_duplicates_bm = _solidify_remove_duplicate_faces(bm)
        print(f"  BMesh removed {removed_duplicates_bm} duplicate faces.")
        if removed_duplicates_bm > 0:
            bm.to_mesh(mesh_data);
            mesh_data.update();
            bm.clear();
            bm.from_mesh(mesh_data)
            print(f"  Refreshed bmesh. Current face count: {len(bm.faces)}")

        # Pass 4: Ray-Casting Internal Face Removal (BMesh) - More conservative now
        if len(bm.faces) > 0:  # Only if there are faces left for raycasting
            print("  BMesh Pass 4: Removing ray-cast internal faces (Conservative)...")
            ray_close_hit_factor = 10.0  # Make this VERY conservative initially
            removed_internal_bm = _solidify_remove_internal_faces(bm, context,
                                                                  ray_dist_factor_from_epsilon=ray_close_hit_factor)
            print(f"  BMesh conservative ray-cast removed {removed_internal_bm} internal faces.")
            if removed_internal_bm > 0:
                bm.to_mesh(mesh_data);
                mesh_data.update();
                bm.clear();
                bm.from_mesh(mesh_data)
                print(f"  Refreshed bmesh. Current face count: {len(bm.faces)}")
        else:
            print("  BMesh Pass 4: Ray-cast SKIPPED (no faces in bmesh)")

        # Pass 5: Fill Holes (BMesh)
        if len(bm.faces) > 0:  # Only if there are faces to operate on
            print("  BMesh Pass 5: Filling holes...")
            _solidify_fill_holes(bm)
            print(f"  BMesh hole filling attempted. BMesh face count: {len(bm.faces)}")
        else:
            print("  BMesh Pass 5: Hole Fill SKIPPED (no faces in bmesh)")

        bm.to_mesh(mesh_data)
        bm.free()
        mesh_data.update()

        final_obj_faces_after_bmesh_ops = len(mesh_data.polygons)
        print(f"BMesh operations group complete. Object face count after BMesh ops: {final_obj_faces_after_bmesh_ops}")
    else:
        print("\n[Solidify Group: BMesh Operations SKIPPED (no faces remaining after Boolean Hack)]")

    # --- Pass 6: Final Cleanup ---
    if len(obj.data.polygons) > 0:
        print("\n[Solidify Pass 6: Final Mesh Cleanup]")
        cleanup_mesh_geometry(obj, context)
    else:
        print("\n[Solidify Pass 6: Final Mesh Cleanup SKIPPED (no faces remaining)]")

    total_removed_estimate = removed_by_blender_op + removed_duplicates_bm + removed_internal_bm  # Boolean hack doesn't return count easily
    print(
        f"\n--- Hybrid Solidification for '{obj.name}' complete. Approx {total_removed_estimate} faces explicitly removed by non-boolean passes. Check final mesh. ---")

    # --- Restore Original Context ---
    if bpy.context.mode != 'OBJECT':
        try:
            bpy.ops.object.mode_set(mode='OBJECT')
        except RuntimeError:
            print("Warning: Could not switch to Object mode for final context restoration.")
    bpy.ops.object.select_all(action='DESELECT')
    for sel_obj in original_selected_objects:
        if sel_obj and sel_obj.name in bpy.data.objects:
            try:
                sel_obj.select_set(True)
            except ReferenceError:
                pass
    if original_active_obj and original_active_obj.name in bpy.data.objects:
        try:
            context.view_layer.objects.active = original_active_obj
            if obj == original_active_obj and obj.mode != original_mode:
                try:
                    bpy.ops.object.mode_set(mode=original_mode)
                except RuntimeError:
                    if obj.mode != 'OBJECT':
                        try:
                            bpy.ops.object.mode_set(mode='OBJECT')
                        except RuntimeError:
                            pass
        except ReferenceError:
            if bpy.data.objects: context.view_layer.objects.active = bpy.data.objects[0]
    elif bpy.data.objects:
        context.view_layer.objects.active = bpy.data.objects[0]
    # --- End Context Restoration ---

    return True

# Updated operator class
class WFC_OT_manual_solidify_active(bpy.types.Operator):
    """Safely remove interior faces from the active mesh object"""
    bl_idname = "mesh.wfc_manual_solidify_active"
    bl_label = "Solidify Active (Multi-Pass)" # Updated label for clarity
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == 'MESH'

    def execute(self, context):
        active_obj = context.active_object

        if not active_obj: # Should be caught by poll, but good check
            self.report({'WARNING'}, "No active object selected.")
            return {'CANCELLED'}
        # Poll already checks for MESH type

        if len(active_obj.data.polygons) == 0:
            self.report({'WARNING'}, "Active mesh has no faces to process.")
            return {'CANCELLED'}

        self.report({'INFO'}, f"Attempting multi-pass solidification on '{active_obj.name}'...")

        try:
            success = safe_solidify_mesh(active_obj, context) # Call the new orchestrator
            if success:
                self.report({'INFO'}, f"Multi-pass solidification completed for '{active_obj.name}'. Check console for details.")
            else:
                self.report({'WARNING'}, f"Multi-pass solidification had issues for '{active_obj.name}'. Check console.")
        except Exception as e:
            self.report({'ERROR'}, f"Error during multi-pass solidification: {str(e)}")
            import traceback
            traceback.print_exc()
            return {'CANCELLED'}

        return {'FINISHED'}

# --- CORRECTED WFC_PT_main_panel ---
class WFC_PT_main_panel(Panel):
    """Main panel for WFC tools"""
    bl_label = "WFC Mesh Slicer"  # <<< THIS WAS MISSING/IMPLIED
    bl_idname = "WFC_PT_main_panel"  # <<< THIS WAS MISSING/IMPLIED
    bl_space_type = 'VIEW_3D'  # <<< THIS WAS MISSING/IMPLIED
    bl_region_type = 'UI'  # <<< THIS WAS MISSING/IMPLIED
    bl_category = 'WFC'  # <<< THIS WAS MISSING/IMPLIED

    def draw(self, context):
        layout = self.layout
        scene = context.scene

        obj = context.active_object
        is_mesh_selected = bool(obj and obj.type == 'MESH')

        # --- Original Slicing Method ---
        box_basic = layout.box()
        box_basic.label(text="Basic Grid Slicing", icon='GRID')
        col_basic = box_basic.column(align=True)
        col_basic.enabled = is_mesh_selected
        op_basic = col_basic.operator("mesh.wfc_slice_mesh", text="Slice Mesh (Basic Grid)")
        col_basic.prop(scene, "wfc_grid_resolution")
        col_basic.prop(scene, "wfc_slice_method")
        col_basic.prop(scene, "wfc_create_guide_cubes")
        col_basic.prop(scene, "wfc_min_vertex_threshold")
        col_basic.prop(scene, "wfc_cleanup_components")

        # --- SNAPPED SLICING METHOD ---
        box_snapped = layout.box()
        box_snapped.label(text="Snapped Grid Slicing", icon='FULLSCREEN_ENTER')
        col_snapped = box_snapped.column(align=True)
        col_snapped.enabled = is_mesh_selected

        col_snapped.operator("mesh.wfc_slice_mesh_snapped_clear_mesh", text="Slice Mesh (Snapped Grid - Modal)")
        col_snapped.operator("mesh.wfc_slice_mesh_snapped", text="Slice (Snapped - Optimized)")
        col_snapped.operator("mesh.wfc_slice_mesh_snapped_old", text="Slice (Snapped - Old Modal)")
        col_snapped.operator("mesh.wfc_slice_mesh_snapped_blocking", text="Slice (Snapped - Blocking)")

        col_snapped.prop(scene, "wfc_snapped_cell_size")
        col_snapped.prop(scene, "wfc_snapped_min_vertex_threshold")
        col_snapped.prop(scene, "wfc_snapped_create_guide_cubes")

        # --- Connection Analysis ---
        box_analysis = layout.box()
        box_analysis.label(text="Connection Analysis", icon='OUTLINER_OB_LIGHTPROBE')
        col_analysis = box_analysis.column(align=True)
        col_analysis.operator("mesh.wfc_analyze_connections", text="Analyze Component Connections")

        # --- Reconstruction Section ---
        box_reconstruct = layout.box()
        box_reconstruct.label(text="Reconstruction", icon='MOD_BUILD')
        col_reconstruct = box_reconstruct.column(align=True)

        # The main operator button. It will read values from scene properties.
        op_button = col_reconstruct.operator("mesh.wfc_reconstruct_from_json", text="Reconstruct from JSON")

        # UI for scene properties that control the operator's behavior
        col_reconstruct.prop(scene, "wfc_rec_source_collection_name", text="Source Collection")
        col_reconstruct.prop(scene, "wfc_rec_cell_size", text="Cell Size")

        # This checkbox now modifies a scene property, which triggers UI updates
        col_reconstruct.prop(scene, "wfc_rec_join_components")

        # --- Manual Cleanup/Utilities Section ---
        box_utils = layout.box()
        box_utils.label(text="Utilities", icon='TOOL_SETTINGS')
        col_utils = box_utils.column(align=True)

        # Enable button only if a mesh is selected
        row_solidify = col_utils.row(align=True)
        row_solidify.enabled = is_mesh_selected  # is_mesh_selected defined at the top of draw()
        row_solidify.operator(WFC_OT_manual_solidify_active.bl_idname, text="Solidify Active Mesh")

        # This 'if' condition will now be responsive
        if scene.wfc_rec_join_components:
            col_reconstruct.prop(scene, "wfc_rec_reconstructed_object_name", text="Output Name")
            col_reconstruct.prop(scene, "wfc_rec_cleanup_originals", text="Hide Originals")


classes = [
    WFC_OT_slice_mesh,
    WFC_OT_slice_mesh_snapped,
    WFC_OT_slice_mesh_snapped_old,
    WFC_OT_slice_mesh_snapped_blocking,
    WFC_OT_slice_mesh_snapped_clearMesh,
    WFC_OT_analyze_connections,
    WFC_OT_reconstruct_from_json,
    WFC_OT_manual_solidify_active,
    WFC_PT_main_panel,
]


def register():
    for cls in classes:
        bpy.utils.register_class(cls)

    # --- Properties for original slicing method ---
    bpy.types.Scene.wfc_grid_resolution = IntProperty(
        name="Grid Resolution",
        description="Number of cubes per axis for basic grid slicing",
        default=10,
        min=2,
        max=50
    )
    bpy.types.Scene.wfc_slice_method = EnumProperty(
        name="Slice Method (Basic)",
        description="How to slice the mesh for basic grid",
        items=[
            ('INTERSECT', "Intersect", "Extract parts intersecting cube volumes"),
            ('BISECT', "Bisect", "Cut mesh with planes"),
            ('BOOLEAN', "Boolean", "Use boolean operations")
        ],
        default='INTERSECT'
    )
    bpy.types.Scene.wfc_create_guide_cubes = BoolProperty(
        name="Create Guide Cubes (Basic)",
        description="Create visual guide cubes for basic grid boundaries",
        default=True
    )
    bpy.types.Scene.wfc_min_vertex_threshold = IntProperty(
        name="Min Vertices (Basic)",
        description="Minimum vertices for a component in basic grid slicing",
        default=10,
        min=1
    )
    bpy.types.Scene.wfc_cleanup_components = BoolProperty(
        name="Cleanup Small Components (Basic)",
        description="Remove small components in basic grid slicing",
        default=True
    )

    # --- PROPERTIES FOR SNAPPED SLICING METHOD ---
    bpy.types.Scene.wfc_snapped_cell_size = FloatVectorProperty(
        name="Snapped Cell Size (X,Y,Z)",
        description="Dimensions of each dividing cube cell for snapped grid",
        default=(1.0, 1.0, 1.0),
        min=0.01,
        subtype='XYZ'
    )
    bpy.types.Scene.wfc_snapped_min_vertex_threshold = IntProperty(
        name="Snapped Min Vertices",
        description="Minimum vertices for a component in snapped grid slicing",
        default=4,
        min=3
    )
    bpy.types.Scene.wfc_snapped_create_guide_cubes = BoolProperty(
        name="Create Snapped Guide Cubes",
        description="Create visual guide cubes for snapped grid boundaries",
        default=True
    )
    bpy.types.Scene.wfc_last_json_path = StringProperty(
        name="Last WFC JSON Path",
        description="Stores the path of the last used WFC JSON file for reconstruction",
        default="",
        subtype='FILE_PATH'
    )
    bpy.types.Scene.wfc_rec_source_collection_name = StringProperty(
        name="Source Collection (Reconstruct)",
        description="Name of the collection containing WFC component meshes for reconstruction",
        default=""
    )
    bpy.types.Scene.wfc_rec_cell_size = FloatVectorProperty(
        name="Cell Size (Reconstruct)",
        description="The size of each grid cell used during slicing for reconstruction",
        default=(1.0, 1.0, 1.0),
        subtype='XYZ'
    )
    bpy.types.Scene.wfc_rec_join_components = BoolProperty(
        name="Join Reconstructed Components",
        description="Join all placed components into a single mesh object",
        default=True  # This will now control the UI directly
    )
    bpy.types.Scene.wfc_rec_reconstructed_object_name = StringProperty(
        name="Reconstructed Object Name",
        description="Name for the newly reconstructed object if components are joined",
        default="WFC_Reconstructed"
    )
    bpy.types.Scene.wfc_rec_cleanup_originals = BoolProperty(
        name="Hide Original Components After Duplication",
        description="If joining, hide the individual components that were duplicated and placed",
        default=True
    )
    bpy.types.Scene.wfc_rec_auto_solidify = BoolProperty(
        name="Auto Solidify (Cell Size Zero)",
        description="Automatically remove internal faces and solidify mesh if cell size is (0,0,0) and components are joined",
        default=True
    )


def unregister():
    del bpy.types.Scene.wfc_snapped_cell_size
    del bpy.types.Scene.wfc_snapped_min_vertex_threshold
    del bpy.types.Scene.wfc_snapped_create_guide_cubes
    if hasattr(bpy.types.Scene, 'wfc_last_json_path'):
        del bpy.types.Scene.wfc_last_json_path

    del bpy.types.Scene.wfc_grid_resolution
    del bpy.types.Scene.wfc_slice_method
    del bpy.types.Scene.wfc_create_guide_cubes
    del bpy.types.Scene.wfc_min_vertex_threshold
    del bpy.types.Scene.wfc_cleanup_components

    if hasattr(bpy.types.Scene, 'wfc_rec_auto_solidify'):
        del bpy.types.Scene.wfc_rec_auto_solidify

    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)

if __name__ == "__main__":
    register()
    print("WFC Mesh Slicer registered successfully!")