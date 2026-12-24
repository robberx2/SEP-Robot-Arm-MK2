#coded by cole
#hours spent: 3

#---------------------------------------------------------------
#GAMEPLAN
#compute only useing trig, no stupid matix
#cole only, no ai help except debug
#may use ai to implement into v5
#use fk to get where forearm will end when in position
#use ik to move arm to there
#kaboom, 6dof, only trig
#---------------------------------------------------------------

import math 

x, y, z = 0, 0, 0
roll, pitch, yaw = 0, 0, 0

def dezero(value):
    if value == 0:
        return 1e-10
    return value

def degrees_to_radians(degrees):
  return degrees * (math.pi / 180)

def radian_to_degree(radian):
  return radian * (180 / math.pi)

class forearm:
    def __init__(self, da3):
        self.roll = 0
        self.elevation = 0
        self.azimuth = 0
        self.x = 0
        self.y = 0
        self.z = 0
        self.da3 = da3
        self.elevation_radian = 0
        self.azimuth_radian = 0
    #why do i have roll in here? no clue, prolly just for completions sake

    def update_position(self, x, y, z):
        self.x = dezero(x)
        self.y = dezero(y)
        self.z = dezero(z)

#keepin roll regualar cause only efrects end effector 
    def update_orientation(self, roll, elevation, azimuth):
        self.roll = roll
        self.elevation = elevation
        self.azimuth = azimuth
        self.elevation_radian = degrees_to_radians(elevation)
        self.azimuth_radian = degrees_to_radians(azimuth)

    def fk_compute(self):
        x = self.x + self.da3 * math.cos(self.elevation_radian) * math.cos(self.azimuth_radian)
        y = self.y + self.da3 * math.cos(self.elevation_radian) * math.sin(self.azimuth_radian)
        z = self.z + self.da3 * math.sin(self.elevation_radian)
        return x, y, z


    def da3(self):
        return self.da3
#why isn't it one class, cause i aint there yet and wanted to save
class arm:
    def __init__(self, da1, da2):
        self.da1 = da1
        self.da2 = da2

    def solvable(self):
        r = math.sqrt(self.x**2 + self.y**2 + self.z**2)
        return abs(self.da1 - self.da2) <= r <= self.da1 + self.da2

    def ik_direct_compute(self):
        r = math.sqrt(self.x**2 + self.y**2)
        ra = math.sqrt(r**2 + self.z**2)
        theta1 = math.atan2(self.y, self.x)
        theta2 = math.atan2(self.z, r)
        theta5 = math.acos(max(-1, min(1, (ra**2 - self.da1**2 - self.da2**2) / (2 * self.da1 * self.da2))))
        theta3 = math.atan2(self.da2 * math.sin(theta5), self.da1 + self.da2 * math.cos(theta5))
        #theta4 = theta2 - theta3
        #theta4 is kinda useless but for compeltions sake it stays 

        base_angle = theta1 
        base_elevation = theta2 + theta3
        elbow_elevation = theta5
        end_effector_angle = base_elevation + elbow_elevation
        return base_angle, base_elevation, elbow_elevation, end_effector_angle


    def update(self, x, y, z):
        self.x = dezero(x)
        self.y = dezero(y)
        self.z = dezero(z)

    def da2(self):
        return self.da2
    
    def da1(self):
        return self.da1

    def x(self):
        return self.x

    def y(self):
        return self.y

    def z(self):
        return self.z

def take_input():
    global x, y, z, azimuth, elevation, roll
    x = float(input("Enter value for x: "))
    y = float(input("Enter value for y: "))
    z = float(input("Enter value for z: "))
    azimuth = float(input("Enter value for azimuth: "))
    elevation = float(input("Enter value for elevation: "))


def main():
    while True:
        take_input()
        arm1 = arm(1, 1)
        forearm1 = forearm(1)
        forearm1.update_position(x, y, z)
        forearm1.update_orientation(roll, elevation, azimuth)
        mx, my, mz = forearm1.fk_compute()
        arm1.update(mx, my, mz)
        if arm1.solvable():
            base_angle, base_elevation, elbow_elevation, end_effector_angle = arm1.ik_direct_compute()

            print("base_angle:", round(radian_to_degree(base_angle)))
            print("base_elevation:", round(radian_to_degree(base_elevation)))
            print("elbow_elevation:", round(radian_to_degree(elbow_elevation)))
            print("end_effector_angle:", round(radian_to_degree(end_effector_angle)))
        else:
            print("Not solvable")

if __name__ == "__main__":
    main()