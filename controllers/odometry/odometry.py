
from controller import Supervisor
import math
import matplotlib.pyplot as plt
import csv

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
#
x = xyz[0]
#XY
y = xyz[1]
#z vertical :non

theta = math.atan2(rotation[3], rotation[0])

dl_total = 0
dr_total = 0

list_x = []
list_y = []
list_theta = []

list_xr = []
list_yr = []
list_thetar = []

list_t = []
list_erreur = []

counter = 0

theta_r_prec = theta
theta_r_total = theta

plt.ion()

while robot.step(timestep) != -1:

    # deplacement des roues
    dl = R * motor_left.getVelocity() * dt
    dr = R * motor_right.getVelocity() * dt

    dl_total += dl
    dr_total += dr

    ds = (dl + dr) / 2
    dtheta = (dr - dl) / L

    # odometrie
    x += ds * math.cos(theta + dtheta/2)
    y += ds * math.sin(theta + dtheta/2)

    theta += dtheta

    # position reelle
    xyz = node.getPosition()
    rotation = node.getOrientation()

    xr = xyz[0]
    yr = xyz[1]

    theta_r = math.atan2(rotation[3], rotation[0])

    diff = theta_r - theta_r_prec

    theta_r_total += math.atan2(
        math.sin(diff), math.cos(diff)
    )

    theta_r_prec = theta_r

    erreur = math.sqrt((x-xr)**2 + (y-yr)**2)

    list_x.append(x)
    list_y.append(y)
    list_theta.append(theta)

    list_xr.append(xr)
    list_yr.append(yr)
    list_thetar.append(theta_r_total)

    list_t.append(robot.getTime())
    list_erreur.append(erreur)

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

    counter += 1

    if counter % 50 == 0:

        print("----")
        print("Roue gauche :", round(dl_total, 3))
        print("Roue droite :", round(dr_total, 3))

        print("Position estimee :", x, y)
        print("Position reelle :", xr, yr)
        print("Erreur :", erreur)

        rmse = math.sqrt(
            sum(e**2 for e in list_erreur) / len(list_erreur)
        )

        print("RMSE :", rmse)

        # trajectoire
        plt.figure(1)
        plt.clf()

        plt.plot(list_x, list_y, 'b',
                 label="Odometry")

        plt.plot(list_xr, list_yr, 'r--',
                 label="Reference")

        # les murs !!!


    children = robot.getRoot().getField("children")

    for i in range(children.getCount()):

        wall = children.getMFNode(i)

        if wall.getTypeName() == "Wall":

            field = wall.getField("size")

            if field is not None:

                size = field.getSFVec3f()
                pos = wall.getPosition()
                rot = wall.getOrientation()

                a = size[0] / 2
                b = size[1] / 2

                X = []
                Y = []

                for u, v in [(-a,-b), (a,-b), (a,b), (-a,b), (-a,-b)]:

                    X.append(pos[0] + rot[0]*u + rot[1]*v)
                    Y.append(pos[1] + rot[3]*u + rot[4]*v)

                plt.plot(X, Y, 'k')










        plt.xlabel("x (m)")
        plt.ylabel("y (m)")
        plt.title("Trajectoire du robot")
        plt.legend()
        plt.axis("equal")
        plt.grid()

        # evolution de la localisation
        plt.figure(2)
        plt.clf()

        plt.subplot(311)
        plt.plot(list_t, list_x, 'b')
        plt.plot(list_t, list_xr, 'r--')
        plt.ylabel("x")
        plt.grid()

        plt.subplot(312)
        plt.plot(list_t, list_y, 'b')
        plt.plot(list_t, list_yr, 'r--')
        plt.ylabel("y")
        plt.grid()

        plt.subplot(313)
        plt.plot(list_t, list_theta, 'b')
        plt.plot(list_t, list_thetar, 'r--')
        plt.ylabel("theta (rad)")
        plt.xlabel("Temps (s)")
        plt.grid()

        plt.tight_layout()
        plt.draw()
        plt.pause(0.001)
        
        #Evolution de l'erreur de localisation
        plt.figure(3)
        plt.clf()
        
        plt.plot(list_t, list_erreur)
        
        plt.xlabel("Temps (s)")
        plt.ylabel("Erreur (m)")
        plt.title("Evolution de l'erreur de localisation")
        plt.grid()

    if command == ord('F'):

        with open("mesures.csv", "w", newline="") as f:

            writer = csv.writer(f)

            writer.writerow([
                "temps", "x", "y", "theta",
                "xr", "yr", "theta_r", "erreur"
            ])

            writer.writerows(zip(
                list_t, list_x, list_y,
                list_theta, list_xr, list_yr,
                list_thetar, list_erreur
            ))

        plt.figure(1)
        plt.savefig("trajectoire.png")

        plt.figure(2)
        plt.savefig("localisation.png")

        print("Resultats sauvegardes")
