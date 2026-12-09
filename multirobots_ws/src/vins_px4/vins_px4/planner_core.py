"""
Core Informed RRT* + OctoMap collision-checking logic.
"""
import numpy as np
from scipy.spatial import cKDTree
import pyoctomap
from ompl import base as ob
from ompl import geometric as og

class OctomapCollisionModel:
	def __init__(self, bt_path: str, drone_radius: float,
				 treat_unknown_as_occupied: bool = False,
				 exact_box_distance: bool = False):
		self.tree = pyoctomap.OcTree(0.1)
		if not self.tree.readBinary(bt_path):
			raise RuntimeError(f"Failed to read OctoMap binary file: {bt_path}")
		
		self.resolution = self.tree.getResolution()
		self.half_size = self.resolution / 2.0
		self.drone_radius = drone_radius
		self.treat_unknown_as_occupied = treat_unknown_as_occupied
		self.exact_box_distance = exact_box_distance

		voxel_circumradius = self.resolution * np.sqrt(3.0) / 2.0
		self.safe_distance = drone_radius + voxel_circumradius
		self.safe_distance_exact = drone_radius

		centers = []
		for leaf in self.tree.begin_leafs():
			if self.tree.isNodeOccupied(leaf):
				centers.append(leaf.getCoordinate())
		if not centers:
			raise RuntimeError("No occupied voxels found in map")
		self.centers = np.asarray(centers, dtype=np.float64)
		self.kdtree = cKDTree(self.centers)

		self.bbx_min = np.array(self.tree.getMetricMin())
		self.bbx_max = np.array(self.tree.getMetricMax())

	def _occupied_clearance(self, p: np.ndarray) -> float:
		if not self.exact_box_distance:
			dist, _ = self.kdtree.query(p, k=1)
			return dist - self.safe_distance
		k = min(8, len(self.centers))
		_, idxs = self.kdtree.query(p, k=k)
		idxs = np.atleast_1d(idxs)
		c_array = self.centers[idxs]
		diffs = np.abs(p - c_array) - self.half_size
		dists = np.linalg.norm(np.maximum(diffs, 0.0), axis=1)
		return np.min(dists) - self.safe_distance_exact
	
	def _classify(self, p:np.ndarray) -> str:
		"""
		'occupied' / 'free' / 'unknown'. pyoctomap's search() returns None directly for never-observed points
		"""
		n = self.tree.search(np.asarray(p).tolist())
		if n is None:
			return "unknown"
		return "occupied" if self.tree.isNodeOccupied(n) else "free"
	
	def is_state_valid(self, p) -> bool:
		p = np.asarray(p, dtype=np.float64)
		if self._occupied_clearance(p) <= 0.0:
			return False
		if self.treat_unknown_as_occupied and self._classify(p) == "unknown":
			return False
		return True

def planning_problem(model: OctomapCollisionModel, start_xyz, goal_xyz, bounds_margin: float = 1.0):
	space = ob.RealVectorStateSpace(3)
	bounds = ob.RealVectorBounds(3)
	lo = model.bbx_min - bounds_margin
	hi = model.bbx_max + bounds_margin
	for i in range(3):
		bounds.setLow(i, float(lo[i]))
		bounds.setHigh(i, float(hi[i]))
	space.setBounds(bounds)

	ss = og.SimpleSetup(space)
	si = ss.getSpaceInformation()

	def is_state_valid(state):
		return model.is_state_valid([state[0], state[1], state[2]])
	ss.setStateValidityChecker(is_state_valid)

	extent = space.getMaximumExtent()
	step = min(model.resolution / 2.0, model.safe_distance / 2.0)
	si.setStateValidityCheckingResolution(step / extent)
	si.setup()

	start = space.allocState()
	goal = space.allocState()

	for i, v in enumerate(start_xyz):
		start[i] = float(v)
	for i, v in enumerate(goal_xyz):
		goal[i] = float(v)
	ss.setStartAndGoalStates(start, goal)
	ss.setOptimizationObjective(ob.PathLengthOptimizationObjective(si))
	ss.setPlanner(og.InformedRRTstar(si))

	return ss
