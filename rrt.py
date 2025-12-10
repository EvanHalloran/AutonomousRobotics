import math
import numpy as np
import random as rand
import matplotlib.pyplot as plt
from matplotlib import patches
from matplotlib import animation
from shapely.geometry import Polygon, Point, box
from shapely import affinity

# The course is an 80x80 grid centered at (0,0); [-40,40]x[-40,40].
course_boundary = box(-40, -40, 40, 40) 

# Store the rectangular obstacles in an array.
obstacles = []
obstacles.append(box(-20, -10, -10, -20))
obstacles.append(box(-30, 7, 13.5, 20))
obstacles.append(box(10, -30, 20, 0))
obstacles.append(box(20, 0, 27, 30))

# Set the car dimensions.
car_length = 2.0
car_width = 1.0

# Set the start and goal configurations.
start = (-30.0, -30.0, math.radians(0.0))
goal = (30.0, 30.0, math.radians(0.0))

# Creates a car polygon given a configuration (x, y, theta).
def car_polygon(x, y, theta):
    l = car_length
    w = car_width

    # Consider a local coordinate system for the car, meaning its center is at
    # (0,0). Then the coordinates for the car's corners will be:
    corners = [(-l/2, -w/2), (-l/2, w/2), (l/2, w/2), (l/2, -w/2)]
    poly = Polygon(corners) # Create the car.

    # Rotate the car by the given angle theta.
    poly = affinity.rotate(poly, math.degrees(theta), origin=(0,0))
    poly = affinity.translate(poly, xoff=x, yoff=y)
    return poly

# Determines if a car configuration collides with the course boundary or any obstracles.
def collides(config, obstacles):
    x, y, theta = config
    poly = car_polygon(x, y, theta) # Make a car out of the configuration.

    # First check if the car collides with the boundary (<=> the boundary polygon doesn't
    # fully contain the car).
    if not course_boundary.contains(poly):
        return True
    # Now check if any of the obstacles interesect with the car.
    for obs in obstacles:
        if poly.intersects(obs):
            return True
    return False

# The nodes of our tree are configurations. There is a field for the node's parent, as well as
# a field for the trajectory of configurations from the parent to this. 
class Node:
    def __init__(self, config, parent, traj_from_parent):
        self.config = config
        self.parent = parent
        self.traj_from_parent = traj_from_parent

# This is the function that moves a configuration x_near in the direction of the 
# sampled configuration x_rand given a distance. The direction in which to move
# is traj_angle. The trajectory traj is a list of configurations that starts with x_near
# and extends in the direction of x_rand. The final configuration in this trajectory
# will become a node of our tree, x_new.
def extend(config, traj_angle, distance):
    x, y, theta = config
    traveled = 0.0 # How much we have currently extended.
    traj = [(x, y, theta)] # Initialize the traj list with the first config.
    if distance <= 0: # If distance is zero or negative, then the entire traj is just x_near.
       return config, traj
    
    dt = 0.1 # Use a fixed time step.
    v = 1.0 # Use a fixed linear velocity.
    steps = int(distance / dt) # Break up the total distance we want to travel into dt equal parts .

    for _ in range(steps):
        # If the remaining distance is less than dt, then use that remaining bit instead.
        step_dist = min(dt, distance - traveled)

        # Dubin's car model update equations!
        x += v * math.cos(theta) * step_dist
        y += v * math.sin(theta) * step_dist
        theta += math.tan(traj_angle) * step_dist

        traveled += step_dist # Keep track of how much of the extension distance we've actually traveled.
        traj.append((x, y, theta)) # Add this new config to the trajectory list.

    # Return the last config (x_new) generated in the extension. This is the ONLY config
    # in this entire trajectory that will become a node in our tree.
    # The trajectory is also returned because it will be used to graph the tree.
    return (traj[-1], traj)

# Given a list of configurations (traj) between x_near and x_new,
# test if any of the configurations have collisions. If they don't, then it is safe to 
# add an edge between x_near and x_new.
def edge_collision(traj, obstacles):
    for config in traj:
        if collides(config, obstacles):
            return True
    return False

# The Euclidean distance between two configurations (x1, y1, theta1) and (x2, y2, theta2).
def config_distance(config1, config2):
    dx = config1[0] - config2[0]
    dy = config1[1] - config2[1]

    # Here we have to be careful when subtracting the angles; since angles are between
    # [0, 2pi), we want the difference of our two angles to be between [0, pi).
    dtheta = (config1[2] - config2[2]) % (math.pi)

    # The standard Euclidean distance in config space (x, y, theta). The slides included a weight;
    # weights are normally between 0 and 1, so I will just choose 0.5
    lambda_weight = 0.5
    distance = math.sqrt(dx**2 + dy**2 + lambda_weight * dtheta**2)
    return distance

# This is our RRT procedure. It takes in a start and a goal configuration, a list of
# polygon obstacles, a number of random iterations we want to sample, and a small distance epsilon
# that will define how long our extensions are.
def RRT(start, goal, obstacles, iterations, epsilon):
    # Boundaries of the course.
    xmin, ymin = -40, -40
    xmax, ymax = 40, 40

    # Create a list of node objects (nodes) and a list of just the node configurations (node_configs).
    starting_node = Node(start, None, [])
    nodes = [starting_node]
    node_configs = [start]

    # Iterate a bunch of times to sample random configurations.
    for _ in range(iterations):
        # Create x_rand, a random configuration in (x, y, theta) space.
        x_random = rand.uniform(xmin, xmax)
        y_random = rand.uniform(ymin, ymax)
        theta_random = rand.uniform(0, 2*math.pi)
        x_rand = (x_random, y_random, theta_random) # The random configuration.

        # If the configration collides with an obstacle, discard it and move to the next iter.
        if collides(x_rand, obstacles):
            continue

        # Find x_near, the nearest node to the sampled configuration x_rand.
        nearest_distance = float('inf')
        nearest_id = 0 # Position of the nearest node in the nodes list.
        for i in range(len(nodes)):
            temp_node = nodes[i]
            temp_distance = config_distance(temp_node.config, x_rand)
            if temp_distance < nearest_distance:
                nearest_distance = temp_distance
                nearest_id = i
        nearest_node = nodes[nearest_id]
        x_near = nearest_node.config

        # Now we know x_near and x_rand, we want to create a node x_new that is a distance
        # of epsilon away from x_near in the direction of x_rand. Let's find this direction by
        # calculating the angle between x_near and x_rand. 
        dx = x_rand[0] - x_near[0]
        dy = x_rand[1] - x_near[1]
        # dy and dx form a right triangle, so the angle between them is 
        # the arctangent of dy/dx.
        angle = math.atan2(dy, dx)
        # THis is only the angle between the configs in the 2D plane, we also need to 
        # take into account their orientations. That will affect how much x_near has to 
        # turn to face towards x_rand.
        traj_angle = ((angle - x_near[2] + math.pi) % (2*math.pi)) - math.pi

        # I have to limit the angle of the trajectory or else the car jerks too much lol.
        angle_limit = math.radians(30) 
        traj_angle = min(angle_limit, traj_angle) 
        traj_angle = max(-angle_limit, traj_angle)

        # Extend the x_near node towards the x_rand sampled configuration,
        # only going a distance of epsilon before creating a new node x_new for our tree.
        x_new, traj = extend(x_near, traj_angle, epsilon)

        # If any of the configurations within traj collide with an obstacle,
        # then we must discard that entire trajectory and restart with a new sample.
        if edge_collision(traj, obstacles):
            continue

        # If the edge is valid, we can finally add x_new as a new node in our tree. Its parent
        # is x_near (whose actual name is nearest_node, x_near is just the config tuple),
        # and the trajectory between x_near and x_new is traj.
        new_node = Node(x_new, nearest_node, traj)
        nodes.append(new_node)
        node_configs.append(x_new)

        # Check if this x_new is within epsilon to the goal. If it is, try
        # to connect them now and end the procedure. 
        if config_distance(x_new, goal) <= epsilon:
            # Find the direction needed to extend x_new to goal.
            dx = goal[0] - x_new[0]
            dy = goal[1] - x_new[1]
            angle_goal = math.atan2(dy, dx)
            traj_angle_goal = ((angle_goal - x_new[2] + math.pi) % (2*math.pi)) - math.pi
            traj_angle_goal = min(angle_limit, traj_angle_goal) 
            traj_angle_goal = max(-angle_limit, traj_angle) 

            # Extend x_new to goal.
            x_goal, traj_goal = extend(x_new, traj_angle_goal, config_distance(x_new, goal))

            # Check that this trajectory doesn't collide with obstacles.                                  
            if not edge_collision(traj_goal, obstacles):
                # Add the goal node to our tree.
                goal_node = Node(goal, new_node, traj_goal + [goal])
                nodes.append(goal_node)

                # Now that we've successfully reached the goal, we can add up all the 
                # tree nodes from start to goal.
                path_nodes = []
                temp = goal_node
                while temp is not None:
                    path_nodes.append(temp)
                    temp = temp.parent
                path_nodes.reverse() # Reverse path_nodes so it goes start -> goal.

                # Combine all trajectories.
                full_traj = []
                for i in range(len(path_nodes)):
                    if i == 0:
                        full_traj.append(path_nodes[i].config)
                    else:
                        # Add all the traj's of the parent 
                        full_traj.extend(path_nodes[i].traj_from_parent[1:])
                return [node.config for node in path_nodes], full_traj, nodes

# Call RRT. It will return back path_nodes which is the entire tree (where the edges are 
# the trajectories (lists of configs) connecting the nodes), and path_traj which is the actual
# path to animate from start to goal.
epsilon = 1.5
iterations = 20000
path_nodes, path_traj, nodes = RRT(start, goal, obstacles, iterations, epsilon)

# Set up the figure.
fig, ax = plt.subplots(figsize=(10,10))
ax.set_title("Scattered Obstacles")
ax.set_aspect('equal', 'box')
ax.set_xlim(-40, 40)
ax.set_ylim(-40, 40)

# Add patches for all of the obstacles.
for obs in obstacles:
    coords = np.array(obs.exterior.coords)
    obs_patch = patches.Polygon(coords, facecolor='blue')
    ax.add_patch(obs_patch)

# Add a patch for the car with start configuration.
car = car_polygon(start[0], start[1], start[2])
car_patch = patches.Polygon(np.array(car.exterior.coords), facecolor='orange')
ax.add_patch(car_patch)

# Plot the entire tree including all trajectories of configs between nodes.
if nodes:
    for node in nodes:
        # If the current node has a parent with non-trivial traj ... (if traj has length 1 then the
        # only configuration is the node itself)
        if node.parent is not None and len(node.traj_from_parent) > 1:
            xs = [config[0] for config in node.traj_from_parent] # Make a list of x coords of the configs.
            ys = [config[1] for config in node.traj_from_parent] # Make a list of y coords of the configs.
            ax.plot(xs, ys, color='gray', linewidth=0.6) # Plot the configs 
else:
    print("Couldn't find path. Increase iterations or re-run.")

# Add the start and goal to the figure. 
ax.plot(start[0], start[1], marker='o', label='start')
ax.plot(goal[0], goal[1], marker='x', label='goal')
ax.legend()

# The frames for the animation are all the configs in path_traj.
frames = path_traj

# Update method to change the car's position and orientation each frame. 
def update(frame_q):
    car = car_polygon(frame_q[0], frame_q[1], frame_q[2])
    coords = np.array(car.exterior.coords)
    car_patch.set_xy(coords)
    return (car_patch,)

# Animate.
ani = animation.FuncAnimation(fig, lambda i: update(frames[i]), frames=len(frames), interval=1, blit=True)
plt.show()
