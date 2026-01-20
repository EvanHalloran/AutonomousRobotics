import math
import numpy as np
import random as rand
import networkx as nx
import matplotlib.pyplot as plt
from shapely import affinity
from matplotlib import patches
from matplotlib import animation
from shapely.geometry import Polygon, Point, box

# The course is an 80x80 grid centered at (0,0); [-40,40]x[-40,40].
course_boundary = box(-40, -40, 40, 40)

# Store the rectangular obstacles in an array.
obstacles = []
obstacle_mode = "SCATTERED"
#obstacle_mode = "NARROW"

if obstacle_mode == "SCATTERED":
    # Set the start and goal configurations.
    start = (-35, -35, math.radians(0.0))
    goal = (35, 35, math.radians(0.0))

    obstacle_min_size = 5.0
    obstacle_max_size = 20.0

    # Generate 8 random obstacles. 
    while len(obstacles) < 8:
        # Width and height are random (bw 5 and 20 respectively).
        width = rand.uniform(obstacle_min_size, obstacle_max_size)
        height = rand.uniform(obstacle_min_size, obstacle_max_size)

        # The center of the obstacle is randomly generated.
        x_center = rand.uniform(-40 + width/2, 40 - width/2)
        y_center = rand.uniform(-40 + height/2, 40 - height/2)
        xmin = x_center - width/2
        xmax = x_center + width/2
        ymin = y_center - height/2
        ymax = y_center + height/2
        new_obstacle = box(xmin, ymin, xmax, ymax)

        # See if this random obstacle collides with anything.
        collision = False
        for obs in obstacles:
            if new_obstacle.intersects(obs):
                collision = True
                break

        # Check that the obstacle does not contain the start or goal
        if new_obstacle.intersects(Point(start[0], start[1])) or new_obstacle.intersects(Point(goal[0], goal[1])):
            collision = True

        # If it doesn't collide with anything, add it to our obstacle list.
        if not collision:
            obstacles.append(new_obstacle)

elif obstacle_mode == "NARROW":
    # Set the start and goal configurations.
    start = (-30, -30, math.radians(0.0))
    goal = (-30, 30, math.radians(0.0))

    # Hard-coded obstacles for a narrow passage.
    obstacles.append(box(-40, 0, 30, -10))
    obstacles.append(box(20, 40, 25, 10))
    obstacles.append(box(10, -35, 20, 0))
    obstacles.append(box(-20, 0, -10, 30))

# Set the car dimensions.
car_length = 2.0
car_width = 1.0

# Creates a car polygon given a configuration (x, y, theta).
def car_polygon(x, y, theta):
    l = car_length
    w = car_width

    # Consider a local coordinate system for the car, meaning its center is at
    # (0,0). Then the coordinates for the car's corners will be:
    corners = [(-l/2, -w/2), (-l/2, w/2), (l/2, w/2), (l/2, -w/2)]
    car = Polygon(corners)  # Create the car.

    # Rotate the car by the given angle theta.
    car = affinity.rotate(car, math.degrees(theta), origin=(0,0))
    car = affinity.translate(car, xoff=x, yoff=y)
    return car

# Determines if a car configuration collides with the course boundary or any obstacles.
def collides(config, obstacles):
    x, y, theta = config
    car = car_polygon(x, y, theta) # Make a car out of the configuration.

    # First check if the car collides with the boundary (<=> the boundary polygon doesn't
    # fully contain the car).
    if not course_boundary.contains(car):
        return True
    # Now check if any of the obstacles interesect with the car.
    for obs in obstacles:
        if car.intersects(obs):
            return True
    return False

# Checks whether two nodes can be connected with an edge using 
# the simple local planner from lecture.
def simple_local_planner(config1, config2):
    # Unpack the configurations.
    x1, y1, theta1 = config1
    x2, y2, theta2 = config2

    # Find the difference between the coordinates and angles.
    dx = x2 - x1
    dy = y2 - y1
    dtheta = ((theta2 - theta1 + math.pi) % (2*math.pi)) - math.pi
    
    # Chop the line segment in workspace between config1 and config2 into 20 different segments,
    # and test that each configuration inbetween is valid.
    for i in range(20):
        step = i / 20
        x_inter = x1 + step*dx
        y_inter = y1 + step*dy
        theta_inter = theta1 + step*dtheta
        config_inter = x_inter, y_inter, theta_inter

        # Check if this intermediate config collides with any obstacles.
        if collides(config_inter, obstacles):
            return False
    return True

# Given a configuration q and a list of obstacles, if q interesects with
# an obstacle, find a configuration c_out outside the obstacle and perform
# binary search on the segment (q, c_out) until the boundary is discovered.
# Then, return a point in C-free just outside this boundary (a valid configuration). 
# If q does not intersect with any obstacles, return None.
def obstacle_boundary_config(q, obstacles):
    # Unpack the configuration.
    q_x, q_y, theta = q
    car = car_polygon(q_x, q_y, theta) # Make a car out of the q configuration.

    # Find the obstacle q is inside.
    obstacle = None
    for obs in obstacles:
        if car.intersects(obs):
            obstacle = obs
            break

    # If q is not inside an obstacle, return None.
    if obstacle is None:
        return None

    # Pick a random direction/angle to look for the obstacle boundary.
    angle = rand.uniform(0, 2*math.pi)
    angle_x = math.cos(angle)
    angle_y = math.sin(angle)

    # Step in this direction until we find a c_out configuration outside the obstacle.
    step_size = 0.5
    num_of_steps = 100
    c_out_x, c_out_y = q_x, q_y

    for i in range(num_of_steps):
        c_out_x += step_size*angle_x 
        c_out_y += step_size*angle_y
        c_out = car_polygon(c_out_x, c_out_y, theta)

        # Stop stepping once we've found a c_out outside the obstacle.
        if not c_out.intersects(obstacle):
            break

    # Binary search between q and c_out to find boundary.
    # I choose 6 "iterations" of binary search so that the segment is chopped 6 times.
    # This reduces the segment to a length 2^6 times smaller than the original which is 
    # very much sufficient. 
    for i in range(6):  
        # Find the coordinates halfway in the segment.
        x_mid = 0.5 * (q_x + c_out_x) 
        y_mid = 0.5 * (q_y + c_out_y)
        mid_config = car_polygon(x_mid, y_mid, theta) 

        # Change the endpoints of the segment accordingly.
        if mid_config.intersects(obstacle):
            q_x, q_y = x_mid, y_mid
        else:
            c_out_x, c_out_y = x_mid, y_mid

    # Step a little bit outside the obstacle's boundary to get a valid node close to boundary.
    x_node = c_out_x + 0.1 * angle_x
    y_node = c_out_y + 0.1 * angle_y

    q_proj = (x_node, y_node, theta)

    # Check to make sure this doesn't result in a collision.
    if collides(q_proj, obstacles):
        return None

    return q_proj


# Set up the figure.
fig, ax = plt.subplots(figsize=(10,10))
ax.set_title("OBPRM")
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

# Add the start and goal to the figure. 
ax.plot(start[0], start[1], marker='o', label='start')
ax.plot(goal[0], goal[1], marker='x', label='goal')
ax.legend()

# Generates a random configuration within the bounds of our course.
def random_config():
    x = rand.uniform(-40, 40)
    y = rand.uniform(-40, 40)
    theta = rand.uniform(-math.pi, math.pi)
    return (x, y, theta)

num_nodes = 0
NUM_SAMPLES = 1000 # Can change this.

# The graph.
R = nx.Graph()
R.add_node("s", config=start) # Add start.
R.add_node("g", config=goal) # Add goal.

# Keep a list of node names for distance queries.
node_list = ["s", "g"]

# Generate nodes until there are NUM_SAMPLES valid ones in our graph.
while num_nodes < NUM_SAMPLES:
    # Generate a random configuration. 
    q_rand = random_config()

    # 10% uniform, 90% obstacle-based.
    if rand.random() < 0.1:
        q = q_rand
    else:
        # If q_rand is in an obstacle, q will be a configuration just outside that obstacle.  
        # If q_rand is not in an obstacle, q will be None.
        q = obstacle_boundary_config(q_rand, obstacles)
        if q is None:
            continue # If q is not in an obstacle, we move on to a new random sample.

    # If this projection is still within an obstacle, discard this sample.
    if collides(q, obstacles):
        continue

    # Else, the configuration is valid and is added to our graph.
    num_nodes += 1 # Add one to the number of nodes.
    node_id = f"n{num_nodes}"
    R.add_node(node_id, config=q) # Add the node to the graph.
    node_list.append(node_id) # Add this node id to our list.

    # The x and y coordinates of the node.
    q_x = q[0]
    q_y = q[1]

    # Plot the node.
    ax.plot(q_x, q_y)

    # Keep a list of distances between q and neighbors.
    # The list dists contains tuples of the form (dist, n),
    # where dist is the distance between n and q.
    dists = []

    # Go through all the previously generated nodes.
    for n in node_list:
        # If n is q, move on.
        if n == node_id:
            continue

        # Get the configuration of the neighbor n.
        n_config = R.nodes[n]["config"]
        n_x = n_config[0]
        n_y = n_config[1]

        # Find the Euclidean distance between q and n.
        dx = q_x - n_x
        dy = q_y - n_y
        dist = math.sqrt(dx**2 + dy**2)

        # Add the pair (dist, n) to the distances list.
        dists.append((dist, n))

    # Sort the distances list by the first elements of the pair (dist, n).
    dists.sort()
    
    # Now the neighbors of q are defined to be the 
    # NUM_OF_NEIGHBORS closest nodes (can change this).
    NUM_OF_NEIGHBORS = 10
    neighbors = [n for (dist, n) in dists[:NUM_OF_NEIGHBORS]]

    # Now go through all of q's neighbors and try to connect an edge between q and n.
    for n in neighbors:
        # Get the configuration of the neighbor n.
            n_config = R.nodes[n]["config"]
            n_x = n_config[0] # n's x coordinate.
            n_y = n_config[1] # n's y coordinate.

            # If an edge can be created between q and n...
            if simple_local_planner(q, n_config):
                R.add_edge(node_id, n) # Add the edge.
                ax.plot([q[0], n_x], [q[1], n_y], color='gray', linewidth=0.3, alpha=0.6) # Plot the edge.

# Now that the roadmap is fully built, we can look for a path between s and g.
path = nx.shortest_path(R, "s", "g")
path_x = [] # List of x coordinates for the path.
path_y = [] # List of y coordinates for the path.

# Go through all the nodes and add them to the path coordinate lists.
for n in path:
    n_config = R.nodes[n]["config"]
    n_x = n_config[0]
    n_y = n_config[1]

    path_x.append(n_x)
    path_y.append(n_y)

# Graph the solution path between s and g.
ax.plot(path_x, path_y, color='red')

# This is the array of configurations that will be animated.
traj = []

# Iterate over all the edges and add all the appropriate frames to traj.
for i in range(len(path)-1):
    config1 = R.nodes[path[i]]["config"]
    config2 = R.nodes[path[i+1]]["config"]

    x1, y1, theta1 = config1
    x2, y2, theta2 = config2

    # Given two nodes connected by an edge, there are three angles involved. First there is theta1 
    # associated with config1. Then the car changes its angle to follow theta_direction which
    # points from theta1 to theta2. After reaching config2, the car spins to reach theta2. 

    # Compute the theta_direction.
    dx = x2 - x1
    dy = y2 - y1
    theta_direction = math.atan2(dy, dx) 

    # Our theta needs to change from theta1 to theta_direction.
    # It will do so over the course of the ten frames. 
    dtheta = ((theta_direction - theta1 + math.pi) % (2 * math.pi)) - math.pi
    for j in range(10):
        step = j / 10
        theta = theta1 + step*dtheta
        traj.append((x1, y1, theta))

    # Now that the car is oriented correctly, it will travel in a straight line 
    # from the first configuration to the second in twenty frames.
    for j in range(20):
        step = j / 20
        x = x1 + step*dx
        y = y1 + step*dy
        traj.append((x, y, theta_direction))

    # Now that the car is at the second cinfuigration, it will turn to be aligned with 
    # config2's angle. Remember that configurations are randomly sampled in C-space, so this
    # config will have a random angle (the whole configuration was tested, of course, to be valid).

    # Spin to the new angle in ten frames.
    dtheta2 = ((theta2 - theta_direction + math.pi) % (2 * math.pi)) - math.pi
    for s in range(10):
        step = s / 10
        theta = theta_direction + step*dtheta2
        traj.append((x2, y2, theta))

# Add the final configuration to the trajectory.
traj.append(R.nodes[path[-1]]["config"])

# The animation function.
def animate(i):
    config = traj[i]
    car = car_polygon(*config)
    car_patch.set_xy(np.array(car.exterior.coords))
    return [car_patch]

# Animate. 
anim = animation.FuncAnimation(fig, animate, frames=len(traj), interval=40, blit=True)
plt.show()
