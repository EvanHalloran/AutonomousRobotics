This repository contains an assortment of algorithms in Python commonly employed for the motion and path-finding of autonomous robots. 

### Dubins Car
The `dubins.py` script contains a standard car model with ($x, y, \theta$) coordinates. Linear and rotational motion is captured through linear velocity ($v$) and rotation velocity ($\omega$), respectively. Given a current coordinate tuple ($x, y, \theta$) and fixed time step $(\Delta t$), we are able to find the coordinates for the car after the time step through the following update equations:

$x' = x + v \\ \cos \theta \cdot \Delta t \implies \Delta x = v \\ \cos \theta \cdot \Delta t$ 

$y' = y + v \\ \sin \theta \cdot \Delta t \implies \Delta y = v \\ \sin \theta \cdot \Delta t$

$\theta ' = \theta + \omega \cdot \Delta t \implies \Delta \theta = \omega \cdot \Delta t$

which, upon dividing both sides by $\Delta t$ and taking the limit, becomes

$\frac{dx}{dt} = v \\ \cos \theta$

$\frac{dy}{dt} = v \\ \sin \theta$

$\frac{d \theta}{dt} = \omega$

The calculus representation of such a system is important from a kinematic perspective, but from a computing standpoint our model will apt for the finite update approximations. Below is a gif detailing a spiral pattern performed when the car has a fixed linear velocity and oscillating rotational velocity. 

![dubins](https://github.com/user-attachments/assets/d98e2796-f1a9-4287-87ef-6ba34dd3bfe4)

### 
