#coded by cole
#hours spent: 3.5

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

class arm:
    def __init__(self, da1, da2, da3):
        self.roll = 0
        self.elevation = 0
        self.azimuth = 0
        self.x = 0
        self.y = 0
        self.z = 0
        self.da3 = da3
        self.elevation_radian = 0
        self.azimuth_radian = 0
        self.da1 = da1
        self.da2 = da2
        self.mx = 0
        self.my = 0
        self.mz = 0
        self.base_angle = 0
        self.base_elevation = 0
        self.elbow_elevation = 0
        self.end_effector_angle = 0
        self.wrist_pitch = 0
        self.wrist_roll = 0
        self.wrist_yaw = 0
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

        base_angle = radian_to_degree(theta1)
        base_elevation = radian_to_degree(theta2 + theta3)
        elbow_elevation = radian_to_degree(theta5)
        end_effector_angle = radian_to_degree(theta2 + theta3 + theta5)
        return base_angle, base_elevation, elbow_elevation, end_effector_angle

    def update_lower(self, x, y, z):
        self.mx = dezero(x)
        self.my = dezero(y)
        self.mz = dezero(z)

    def get_da2(self):
        return self.da2
    
    def get_da1(self):
        return self.da1

    def get_x(self):
        return self.x

    def get_y(self):
        return self.y

    def get_z(self):
        return self.z

    def get_mx(self):
        return self.mx

    def get_my(self):
        return self.my

    def get_mz(self):
        return self.mz

    def compute_full(self):
        mx, my, mz = self.fk_compute()
        self.update_lower(mx, my, mz)
        self.base_angle, self.base_elevation, self.elbow_elevation, self.end_effector_angle = self.ik_direct_compute()
        self.wrist_pitch = -1 * self.elevation
        self.wrist_roll = self.roll
        self.wrist_yaw = (self.azimuth + 180) % 360

    def get_base_angle(self):
        return self.base_angle

    def get_base_elevation(self):
        return self.base_elevation

    def get_elbow_elevation(self):
        return self.elbow_elevation

    def get_end_effector_angle(self):
        return self.end_effector_angle

    def get_wrist_pitch(self):
        return self.wrist_pitch

    def get_wrist_roll(self):
        return self.wrist_roll

    def get_wrist_yaw(self):
        return self.wrist_yaw
        

def take_input():
    global x, y, z, azimuth, elevation, roll
    x = float(input("Enter value for x: "))
    y = float(input("Enter value for y: "))
    z = float(input("Enter value for z: "))
    azimuth = float(input("Enter value for azimuth: "))
    elevation = float(input("Enter value for elevation: "))
    roll = float(input("Enter value for roll: "))

arm1 = arm(1, 1, 1)

def main():
    while True:
        take_input()
        arm1.update_position(x, y, z)
        arm1.update_orientation(roll, elevation, azimuth)
        if arm1.solvable():
            arm1.compute_full()

            print("base_angle:", round(arm1.get_base_angle()))
            print("base_elevation:", round(arm1.get_base_elevation()))
            print("elbow_elevation:", round(arm1.get_elbow_elevation()))
            print("end_effector_angle:", round(arm1.get_end_effector_angle()))
            print("wrist_pitch:", round(arm1.get_wrist_pitch()))
            print("wrist_roll:", round(arm1.get_wrist_roll()))
            print("wrist_yaw:", round(arm1.get_wrist_yaw()))
        else:
            print("Not solvable")

if __name__ == "__main__":
    main()