
from controller import Supervisor
import math

robot = Supervisor()

timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000

R = 0.021
L = 0.108
speed = 3

keyboard = robot.getKeyboard()
keyboard.enable(timestep)

motor_left = robot.getDevice("motor.left")
motor_right = robot.getDevice("motor.right")

motor_left.setPosition(float('inf'))
motor_right.setPosition(float('inf'))

motor_left.setVelocity(0)
motor_right.setVelocity(0)

node = robot.getSelf()

xyz = node.getPosition()
rotation = node.getOrientation()

x = xyz[0]
y = xyz[1]

theta = math.atan2(rotation[3], rotation[0])

# point de destination
xd = 0.4
yd = 0.3

counter = 0

while robot.step(timestep) != -1:

    dl = R * motor_left.getVelocity() * dt
    dr = R * motor_right.getVelocity() * dt

    ds = (dl + dr) / 2
    dtheta = (dr - dl) / L

    x += ds * math.cos(theta + dtheta/2)
    y += ds * math.sin(theta + dtheta/2)

    theta += dtheta

    # changement de repere
    dx = xd - x
    dy = yd - y

    xl = math.cos(theta)*dx + math.sin(theta)*dy

    yl = -math.sin(theta)*dx + math.cos(theta)*dy

    distance = math.sqrt(xl**2 + yl**2)
    angle = math.atan2(yl, xl)

    counter += 1

    if counter % 50 == 0:

        print("Position robot :", x, y)
        print("Position locale :", xl, yl)
        print("Distance :", distance)
        print("Angle :", math.degrees(angle))
        print("-------------------")

    command = keyboard.getKey()

    if command == keyboard.UP:
        motor_left.setVelocity(speed)
        motor_right.setVelocity(speed)

    elif command == keyboard.DOWN:
        motor_left.setVelocity(-speed)
        motor_right.setVelocity(-speed)

    elif command == keyboard.LEFT:
        motor_left.setVelocity(-speed)
        motor_right.setVelocity(speed)

    elif command == keyboard.RIGHT:
        motor_left.setVelocity(speed)
        motor_right.setVelocity(-speed)

    elif command == ord('S'):
        motor_left.setVelocity(0)
        motor_right.setVelocity(0)
