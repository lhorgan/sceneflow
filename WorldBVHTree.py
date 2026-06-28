import sys

from mathutils.bvhtree import BVHTree

# world_origin = (0.0, 0.0, 0.0)
# world_direction = (0.0, 0.0, -1.0)

# docs.blender.org/api/current/mathutils.bvhtree.html

class WorldBVHTree:
    def __init__(self, tree, object, depsgraph):
        self.tree = tree
        self.object = object
        self.depsgraph = depsgraph
        self.inv_matrix = self.object.matrix_world.inverted()
        self.matrix_world = self.object.matrix_world

    @staticmethod
    def FromObject(object, depsgraph, deform=True, cage=False, epsilon=0.0):
        tree = BVHTree.FromObject(object, depsgraph, deform, cage, epsilon)
        return WorldBVHTree(tree, object, depsgraph)
    
    def ray_cast(self, origin, direction, distance=sys.float_info.max):
        local_origin = self.inv_matrix @ origin
        local_direction = self.inv_matrix.to_3x3() @ direction
        loc, norm, idx, dist = self.tree.ray_cast(local_origin, local_direction, distance)
        if loc:
            world_hit_loc = self.matrix_world @ loc
        return world_hit_loc, norm, idx, dist
