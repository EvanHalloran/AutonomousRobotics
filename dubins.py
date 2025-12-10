import matplotlib.pyplot as plt
import matplotlib.animation as animation 
import numpy as np 
from matplotlib.patches import Rectangle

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

# CONTROL VECTOR: lists to store linear (v) and angular velocities (w)
vdata, wdata = [], []

# Fill out the velocity arrays with values for each of the 500 animation frames
for i in range(500):
    vdata.append(25)
    wdata.append(0.7*i)

# Initialize position and angle 
xdata.append(0)
ydata.append(0)
thetadata.append(1)
delta_t = 0.1 # delta_t is constant throughout the procedure

# The animation function that is called for each of the 500 frames
def animate(i):
    # The relevant update equations to find the new position and angle of the car, from lecture
    x = xdata[-1] + vdata[i]*np.cos(thetadata[-1])*delta_t
    y = ydata[-1] + vdata[i]*np.sin(thetadata[-1])*delta_t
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
	
plt.title('Dubins Car Model Spiral') 
plt.axis('off') 

# matplotlib animation function
anim = animation.FuncAnimation(fig, animate, init_func=init, 
							frames=500, interval=20, blit=True)

anim.save('dubins.gif',writer='pillow')
