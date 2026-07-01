import bpy
import numpy as np
import cv2
import sys
import random

from mathutils import Vector, Matrix
from mathutils.geometry import intersect_line_line, intersect_line_plane
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils import interpolate
#from WorldBVHTree import WorldBVHTree

# barycentric coordinates
# https://share.google/aimode/4Bm9mILLIgaGsO6IV
class TriangleQuery:
    def __init__(self, depsgraph):
        self.depsgraph = depsgraph
        self.mes = {}
        self.matrix_worlds = {}

    def get_loc(self, object, index, weights):
        if object not in self.mes:
            me = object.evaluated_get(self.depsgraph).to_mesh()
            me.calc_loop_triangles()
            self.mes[object] = me
            self.matrix_worlds[object] = object.matrix_world
        else:
            me = self.mes[object]

        vertices = self.get_world_triangle(me, object, index)

        target_loc = Vector((0, 0, 0))
        for i in range(3):
            target_loc += weights[i] * vertices[i]
        
        return target_loc
    
    def get_world_triangle(self, me, object, index):
        triangle = me.loop_triangles[index]
        vertices = [me.vertices[triangle.vertices[i]].co for i in range(3)]
        matrix_world = self.matrix_worlds[object]
        #print(vertices)
        for i in range(len(vertices)):
            vertices[i] = matrix_world @ vertices[i]
        return vertices

class WorldBVHTree:
    def __init__(self, tree, object, depsgraph, me=None):
        self.tree = tree
        self.object = object
        self.depsgraph = depsgraph
        self.inv_matrix = self.object.matrix_world.inverted()
        self.matrix_world = self.object.matrix_world

        self.me = me

    @staticmethod
    def FromObject(object, depsgraph):
        tree = BVHTree.FromObject(object, depsgraph)
        return WorldBVHTree(tree, object, depsgraph)

    @staticmethod
    def TrianglesMan(object, depsgraph):
        # https://share.google/aimode/CEfe0RXhhdi5IRsLJ
        # idk how Google found this information

        me = object.evaluated_get(depsgraph).to_mesh()
        me.calc_loop_triangles()

        vertices = [v.co for v in me.vertices]
        triangles = [tri.vertices for tri in me.loop_triangles]

        tree = BVHTree.FromPolygons(vertices, triangles, all_triangles=True)

        return WorldBVHTree(tree, object, depsgraph, me=me)
    
    def ray_cast(self, origin, direction, distance=sys.float_info.max):
        local_origin = self.inv_matrix @ origin
        local_direction = self.inv_matrix.to_3x3() @ direction
        loc, norm, idx, dist = self.tree.ray_cast(local_origin, local_direction, distance)
        if loc:
            world_hit_loc = self.matrix_world @ loc

        return world_hit_loc, norm, idx, dist
    
    def get_world_triangle(self, index):
        triangle = self.me.loop_triangles[index]
        vertices = [self.me.vertices[triangle.vertices[i]].co for i in range(3)]
        #print(vertices)
        for i in range(len(vertices)):
            vertices[i] = self.matrix_world @ vertices[i]
        return vertices
    
def get_full_projection_matrix():
    cam_obj = bpy.context.scene.camera
    cam_data = cam_obj.data
    f = 277.777777#cam_data.lens / 1000
    K = Matrix((
               (f, 0, 100, 0),
               (0, f, 100, 0),
               (0, 0, 1, 0)
        ))

    print("intrinsic matrix")
    print(K)

    P = cam_obj.matrix_world.inverted()
    #P = Matrix([row for row in P[0:3]])
    return K @ P

def place_empty(pos, name=None):
    if name is None:
        name = f"empty_{x}_{y}_{z}"
        
    marker = bpy.data.objects.new(name, None)
    marker.empty_display_type = "SPHERE"
    marker.empty_display_size = 0.5
    marker.location = pos
    bpy.context.scene.collection.objects.link(marker)

def mark_cam_pixel(x, y, f, cam_to_world_mat, cam_center, pixel_pitch, res_x, res_y):
    cam_center = cam_to_world_mat.to_translation()
    cam_center = cam_center.to_4d()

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
    output = np.zeros((res_y, res_x))

    print("PIXEL PITCH ", pixel_pitch)

    for y in range(res_y):
        print(f"y={y}")
        for x in range(res_x):
            #print(f"x={x}")
            p0 = cam_center
            p1 = Vector([0.2, 0.2, -f / 1000, 1])
            p1 = Vector([(x-res_x//2)*pixel_pitch, (y-res_y//2)*pixel_pitch, -f / 1000, 1])
            
            #print("p1: ", p1)

            #p0 = cam_to_world_mat @ p0
            p1 = cam_to_world_mat @ p1
            p0 = p0.xyz / p0.w
            p1 = p1.xyz / p1.w

            #place_empty(p0, "p0")
            #place_empty(p1, "p1")

            direction = p1 - p0
            depsgraph = bpy.context.evaluated_depsgraph_get()
            scene = bpy.context.scene

            result, location, normal, index, hit_obj, matrix = scene.ray_cast(
                depsgraph, p0, direction
            )
            
            if result:
                dist = (location - p1).length
                #draw_vector(p0.to_3d(), location.to_3d())
                output[res_y-y-1][x] = dist
            else:
                output[res_y-y-1][x] = 0
    
    output = ((255 / (np.max(output) - np.min(output))) * (output - np.min(output)))
    cv2.imwrite("output_image.jpg", output)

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
    sensor_width = cam_data.sensor_width / 1000
    pixel_pitch = sensor_width / res_x

    print("SENSOR WIDTH ", sensor_width)
    
    #mark_cam_pixel(0, 0, f, world_to_cam_mat, cam_center, pixel_pitch, res_x, res_y)
    return bvh_tree_thing(0, 0, f, world_to_cam_mat, cam_center, pixel_pitch, res_x, res_y)

def bvh_tree_thing(x, y, f, cam_to_world_mat, cam_center, pixel_pitch, res_x, res_y):
    cam_center = cam_to_world_mat.to_translation()
    cam_center = cam_center.to_4d()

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
    output = np.zeros((res_y, res_x))

    print("PIXEL PITCH ", pixel_pitch)

    bvh_trees = {}
    intersected_points = []

    for y in range(res_y):
        print(f"y={y}")
        for x in range(res_x):
            #print(f"x={x}")
            p0 = cam_center
            p1 = Vector([0.2, 0.2, -f / 1000, 1])
            p1 = Vector([(x-res_x//2)*pixel_pitch, (y-res_y//2)*pixel_pitch, -f / 1000, 1])
            
            #print("p1: ", p1)

            #p0 = cam_to_world_mat @ p0
            p1 = cam_to_world_mat @ p1
            p0 = p0.xyz / p0.w
            p1 = p1.xyz / p1.w

            #place_empty(p0, "p0")
            #place_empty(p1, "p1")

            direction = p1 - p0
            depsgraph = bpy.context.evaluated_depsgraph_get()
            scene = bpy.context.scene

            result, location, normal, index, hit_obj, matrix = scene.ray_cast(
                depsgraph, p0, direction
            )
            
            if result:
                if hit_obj not in bvh_trees:
                    bvh_trees[hit_obj] = WorldBVHTree.TrianglesMan(hit_obj, depsgraph)
                bvh = bvh_trees[hit_obj]
                bvh_loc, bvh_nrm, tri_index, dist_bvh_from_orig = bvh.ray_cast(p0, direction)
                #print(bvh.me.loop_triangles[tri_index])
                
                verts = bvh.get_world_triangle(tri_index)
                weights = interpolate.poly_3d_calc(verts, bvh_loc)

                #print(weights)

                intersect_info = {
                    "obj": hit_obj.name,
                    "tri_index": tri_index,
                    "weights": weights,
                    "x": x,
                    "y": y
                }
                intersected_points.append(intersect_info)

                dist = (location - p1).length
                dist_bvh = (bvh_loc - p1).length
                #print(dist, dist_bvh, dist_bvh - dist)
                output[res_y-y-1][x] = dist_bvh
            else:
                output[res_y-y-1][x] = 0
    
    output = ((255 / (np.max(output) - np.min(output))) * (output - np.min(output)))
    cv2.imwrite("output_image.jpg", output)

    print("RESULTS")
    print(result)
    print(location)
    print(normal)
    print(index)
    print(hit_obj)
    print(matrix)
    return intersected_points
    
def draw_vector(p0, p1):    
    mesh = bpy.data.meshes.new("RayMesh")
    mesh.from_pydata([p0, p1], [(0, 1)], [])   # 2 verts, 1 edge joining them, no faces
    mesh.update()

    obj = bpy.data.objects.new("RayViz", mesh)
    bpy.context.collection.objects.link(obj)
   
def main2(intersected_points):
    depsgraph = bpy.context.evaluated_depsgraph_get()
    triangle_query = TriangleQuery(depsgraph)

    P = get_full_projection_matrix()
    # print("THE FULL MATRIX")
    # print(P)

    flow = np.zeros((200, 200, 3))

    for intersect_info in intersected_points:
        object = bpy.data.objects.get(intersect_info["obj"])
        index = intersect_info["tri_index"]
        weights = intersect_info["weights"]
        loc = triangle_query.get_loc(object, index, weights)
        loc_h = Vector((loc.x, loc.y, loc.z, 1.0))
        proj = P @ loc_h
        proj = proj.xy / proj.z

        x_start = intersect_info["x"]
        y_start = intersect_info["y"]

        x = int(proj.x)
        y = int(proj.y)

        x = 200 - x - 1
        y_start = 200 - y_start - 1

        print(x_start, x, y_start, y)
        
        random_num = random.randint(0, 1000)

        #flow[y][x] = 255
        if random_num < 20:
            cv2.arrowedLine(flow, (x_start, y_start), (x, y), (0, 255, 0), 1)
        #print(proj)
        #print("LOC IS", loc)
    cv2.imwrite("flow.jpg", flow)
    print("LOC IS ", loc)


bpy.context.scene.frame_set(1)
intersected_points = main()
bpy.context.scene.frame_set(20)
main2(intersected_points)
#draw_vector(Vector((0.0, 0.0, 0.0)), Vector((1.0, 2.0, 3.0)))