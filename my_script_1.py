import bpy

from mathutils import Vector, Matrix
from mathutils.geometry import intersect_line_line, intersect_line_plane
from mathutils import Vector

def place_empty(pos, name=None):
    if name is None:
        name = f"empty_{x}_{y}_{z}"
        
    marker = bpy.data.objects.new(name, None)
    marker.empty_display_type = "SPHERE"
    marker.empty_display_size = 0.5
    marker.location = pos
    bpy.context.scene.collection.objects.link(marker)

def mark_cam_pixel(x, y, f, cam_to_world_mat, cam_center):
    cam_center = cam_to_world_mat.to_translation()

    image_center = Vector([0, 0, -f / 1000, 1])
    
    print("Image center before multiply")
    print(image_center)
    
    print("Cam to world mat")
    print(cam_to_world_mat)
    
    image_center = cam_to_world_mat @ image_center
    
    print("Image center after multiply")
    print(image_center)
    
    image_center = image_center.xyz / image_center.w
    
    #print(image_center)
    place_empty(image_center, "pixel")

    p0 = cam_center
    p1 = image_center
    direction = p1 - p0
    depsgraph = bpy.context.evaluated_depsgraph_get()
    scene = bpy.context.scene

    result, location, normal, index, hit_obj, matrix = scene.ray_cast(
        depsgraph, p0, direction
    )

    print("RESULTS")
    print(result)
    print(location)
    print(normal)
    print(index)
    print(hit_obj)
    print(matrix)

def main():
    # Get the currently active camera in the scene
    cam_obj = bpy.context.scene.camera
    cam_data = cam_obj.data

    # World to camera matrix
    world_to_cam_mat = cam_obj.matrix_world
    cam_to_world_mat = world_to_cam_mat.inverted()
    print(cam_to_world_mat)

    cam_center = world_to_cam_mat.to_translation()

    #place_empty(cam_center, "cam_center")

    pt = Vector([1, 2, 3, 1])
    f = cam_data.lens
    print(f"Focal length: {f}")

    scene = bpy.context.scene
    res_x = scene.render.resolution_x
    res_y = scene.render.resolution_y
    sensor_width = cam_data.sensor_width
    pixel_pitch = sensor_width / res_x
    
    mark_cam_pixel(0, 0, f, world_to_cam_mat, cam_center)

 
def draw_vector(p0, p1):    
    mesh = bpy.data.meshes.new("RayMesh")
    mesh.from_pydata([p0, p1], [(0, 1)], [])   # 2 verts, 1 edge joining them, no faces
    mesh.update()

    obj = bpy.data.objects.new("RayViz", mesh)
    bpy.context.collection.objects.link(obj)
   
main()
#draw_vector(Vector((0.0, 0.0, 0.0)), Vector((1.0, 2.0, 3.0)))