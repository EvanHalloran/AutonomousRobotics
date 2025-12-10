import matplotlib.pyplot as plt
import matplotlib.animation as animation 
import numpy as np 
from matplotlib.patches import Rectangle
import math

fig = plt.figure()
ax = plt.axes(xlim=(-50, 50), ylim=(-50, 50))
line, = ax.plot([], [], lw=2)

car_length = 4
car_width = 2
car = Rectangle((0, 0), car_length, car_width, fc='red', ec='black')
ax.add_patch(car)

# Initialization function
def init():
    line.set_data([], []) # Empty plot
    car.set_xy((0, 0)) # Initial car position
    return line, car

# STATE VECTOR: lists to store positions (x, y) and angles (theta)
xdata, ydata, thetadata = [], [], []

# CONTROL VECTOR: constant linear velocity (v), list of angular velocities (w), and list of errors
v = 5
wdata = []
edata = []

# Initialize position and angle 
xdata.append(-50)
ydata.append(-40)
thetadata.append(1)
delta_t = 0.1 # delta_t is constant throughout the procedure

# Track to follow (square of side length 80 centered at origin)
coords1 = [-40, -40]
coords2 = [-40, 40]
coords3 = [40, 40]
plt.plot(coords1, coords2) # left face
plt.plot(coords2, coords3) # top face
plt.plot(coords3, coords2) # right face
plt.plot(coords2, coords1) # bottom face

# Constants
K_i = 0.008
K_p = 0.17
K_d = 0.42

# The animation function that is called for each of the 700 frames
def animate(i):
    # Calculate the error (Positive errors = inside box, negative errors = outside box)
    error = 0
 
    # The four cases when the car is outside the square track and closest to a face
    if xdata[-1] <= -40 and ydata[-1] >= -40 and ydata[-1] <= 40: # left of the left face
        error = xdata[-1] + 40
    elif ydata[-1] >= 40 and xdata[-1] >= -40 and xdata[-1] <= 40: # above the top face
        error = 40 - ydata[-1]
    elif xdata[-1] >= 40 and ydata[-1] >= -40 and ydata[-1] <= 40: # right of the right face
        error = 40 - xdata[-1]
    elif ydata[-1] <= -40 and xdata[-1] >= -40 and xdata[-1] <= 40: # below the bottom face
        error = ydata[-1] + 40

    # The four cases when the car is outside the square track and closest to a corner
    elif xdata[-1] <= -40 and ydata[-1] >= 40: # outside top left corner
        error = -1*math.sqrt((xdata[-1] + 40)**2 + (ydata[-1] - 40)**2)
    elif xdata[-1] >= 40 and ydata[-1] >= 40: # outside top right corner
        error = -1*math.sqrt((xdata[-1] - 40)**2 + (ydata[-1] - 40)**2)
    elif xdata[-1] >= 40 and ydata[-1] <= -40: # outside the bottom right corner
        error = -1*math.sqrt((xdata[-1] - 40)**2 + (ydata[-1] + 40)**2)
    elif xdata[-1] <= -40 and ydata[-1] <= -40: # outside the bottom left corner
        error = -1*math.sqrt((xdata[-1] + 40)**2 + (ydata[-1] + 40)**2)

    else: # car is inside square, find closest face (these will be positive)
        left = abs(xdata[-1] + 40)
        top = abs(40 - ydata[-1])
        right = abs(40 - xdata[-1])
        bottom = abs(ydata[-1] + 40)
        error = min(left, top, right, bottom)
    
    # Add the error
    edata.append(error)

    # Integral
    e_int = 0
    for j in range(i):
        e_int += edata[j]
    e_int *= delta_t

    # Derivative
    if i == 0:
        e_der = 0
    else:
        e_der = (edata[-1] - edata[-2]) / delta_t

    # PID
    u = K_p*edata[-1] + K_i*e_int + K_d*e_der
    wdata.append(u) # u is our w(t)

    # The relevant update equations to find the new position and angle of the car, from lecture
    x = xdata[-1] + v*np.cos(thetadata[-1])*delta_t
    y = ydata[-1] + v*np.sin(thetadata[-1])*delta_t
    theta = thetadata[-1] + wdata[i]*delta_t
	
	# Add these new states to the state vectors
    xdata.append(x) 
    ydata.append(y)
    thetadata.append(theta)
    line.set_data(xdata, ydata)

    # Calculate the change in positions and angle to orient the car properly for each frame
    dx = xdata[-1] - xdata[-2]
    dy = ydata[-1] - ydata[-2]
    angle = np.degrees(np.arctan2(dy, dx)) 
 
    # Set the car's position and angle
    car.set_xy([xdata[-1] - car_length/2, ydata[-1] - car_width/2])
    car.angle = angle
    return line, car
	
plt.title('Square Track') 
plt.axis('off') 

# matplotlib animation function
anim = animation.FuncAnimation(fig, animate, init_func=init, 
							frames=700, interval=20, blit=True)

anim.save('SquareTrack.gif',writer='pillow')
