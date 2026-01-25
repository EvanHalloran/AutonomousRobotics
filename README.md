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

### PID Controller
A PID controller (proportional-integral-derivative) is a method of motion controlling that relies on the error function $e(t)=y(t)-r(t)$ between the desired trajectory $y(t)$ and the actual trajectory $r(t)$. After the error is calculated each time step, a correctional sum of the form $K_pe(t) + K_i \int_0^t e(t)dt + K_d \frac{de(t)}{dt}$ is added to the trajectory $r(t)$, effectively shrinking the error over time. The constants $K_p$, $K_i$, $K_d$ must be fine-tuned so that the error of the controller shrinks in time. The `pid.py` script illustrates this method with a car that follows a sqaure track. The position of the car is $r(t)$ and the graph of the track is the desired trajectory $y(t)$. Below is a gif showing the PID controller guiding the car along the track. 

![SquareTrack](https://github.com/user-attachments/assets/d915977e-7bb7-49c9-839f-f74b162e6d60)

