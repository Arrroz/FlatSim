import numpy as np
from physics import utils, body
from control.leg_controllers import SupportingLegController
from control.pid import PIDController

class BodyController():

    def __init__(self, body: body.Body, leg_controllers: list[SupportingLegController], kp=20, ki=0, kd=20):
        self.body = body
        self.leg_controllers = leg_controllers
        
        self.pid = PIDController(kp=kp, ki=ki, kd=kd)
        
    def update(self, dt, ref, dref=np.zeros((3,))):
        for lc in self.leg_controllers:
            lc.update_matrices()

        # Find pose and velocity errors
        error = ref - self.body.pose
        derror = dref - self.body.vel
        
        # Get reference acceleration as the output of a PID controller
        acc_ref = self.pid.update(dt, error, derror)

        system_inertia = np.diag([self.body.mass, self.body.mass, self.body.moi]) - sum([lc.dynamic_constraints_body_mat for lc in self.leg_controllers])
        system_bias = - self.body.mass * np.concatenate((utils.gravity, [0])) - sum([lc.dynamic_constraints_vec for lc in self.leg_controllers])

        lsMat = np.zeros((3,0))
        for lc in self.leg_controllers:
            lsMat = np.hstack((lsMat, lc.dynamic_constraints_freedom_mat))
        lsVec = system_inertia @ acc_ref + system_bias

        lsSol, *_ = np.linalg.lstsq(lsMat, lsVec, rcond=None)

        acc = np.linalg.inv(system_inertia) @ (lsMat @ lsSol - system_bias)

        idx = 0
        for lc in self.leg_controllers:
            freedoms = lc.dynamic_constraints_freedom_mat.shape[1]
            wrench = (lc.dynamic_constraints_freedom_mat @ lsSol[idx:idx+freedoms]
                      + lc.dynamic_constraints_body_mat @ acc
                      + lc.dynamic_constraints_vec)
            idx += freedoms
            lc.update(wrench, acc)

        # # Get required wrench as a function of the reference acceleration
        # wrench_ref = (np.diag([self.body.mass, self.body.mass, self.body.moi]) @
        #               (acc_ref - np.concatenate((utils.gravity, [0]))))

        # # Solve the wrench distribution problem
        # nLegs = len(self.leg_controllers)

        # if nLegs == 1: # monoped
        #     self.leg_controllers[0].update(wrench_ref)
        #     return

        # JL = np.zeros((nLegs, 3*nLegs))
        # kL = np.zeros((nLegs,))
        # for i in range(nLegs):
        #     lc = self.leg_controllers[i]
        #     lc.update_matrices() # TODO: requiring the jacobians to be calculcated by the legs first is annoying for the distributed control

        #     Jl = np.block([lc.link_jacobians[-1].T, lc.rotation_jacobians[-1].T])
        #     JL[i, 3*i:3*(i+1)] = Jl[2, :]

        #     kl = lc.gravity_efforts # TODO: implement M and N components compensation
        #     kL[i] = kl[2]

        # gamma = np.tile(np.eye(3), nLegs)
        
        # lsVec = np.concatenate((wrench_ref, kL))
        # lsMat = np.concatenate([gamma, JL])

        # wrenches, _, _, _ = np.linalg.lstsq(lsMat, lsVec, rcond=None)

        # for i in range(nLegs):
        #     wrench = wrenches[3*i:3*(i+1)]

        #     self.leg_controllers[i].update(wrench)


class WholeBodyController():

    def __init__(self, body: body.Body, leg_controllers: list[SupportingLegController], kp=50, ki=10, kd=20):
        self.body = body
        self.leg_controllers = leg_controllers

        self.pid = PIDController(kp=kp, ki=ki, kd=kd)
        
    def update(self, dt, ref, dref=np.zeros((3,))):
        # Find pose and velocity errors
        error = ref - self.body.pose
        derror = dref - self.body.vel
        
        # Get reference acceleration as the output of a PID controller
        acc_ref = self.pid.update(dt, error, derror)

        # Solve the leg influence distribution problem
        lsMat = np.zeros((3,0))
        parasite_influences = np.zeros((3,))

        for lc in self.leg_controllers:
            lc.update_matrices() # TODO: requiring the jacobians to be calculcated by the legs first is annoying for the distributed control

            body_jacobian = np.vstack((lc.link_jacobians[-1], lc.rotation_jacobians[-1]))
            body_jacobian_derivative = np.vstack((lc.link_jacobian_derivatives[-1], lc.rotation_jacobian_derivatives[-1]))

            leg_input_dynamics = body_jacobian @ np.linalg.inv(lc.inertia)

            lsMat = np.hstack((lsMat, leg_input_dynamics[:,1:]))
            parasite_influences += ((body_jacobian_derivative - leg_input_dynamics @ lc.cc_matrix) @ lc.joint_velocities
                                    + leg_input_dynamics @ lc.gravity_efforts)

        lc = self.leg_controllers[0] # TODO: the gravity influence should be leg agnostic
        body_jacobian = np.vstack((lc.link_jacobians[-1], lc.rotation_jacobians[-1]))
        gravity_influence = np.concatenate((utils.gravity, [0])) # WARNING: this is actually much more complex than shown and very complicated to decompose in such a way that this is one of the terms
        # gravity_influence = body_jacobian @ np.linalg.inv(lc.inertia) @ body_jacobian.T @ np.concatenate((utils.gravity, [0])) * self.body.mass
        
        lsVec = acc_ref - parasite_influences - gravity_influence

        torques, _, _, _ = np.linalg.lstsq(lsMat, lsVec, rcond=None)

        i = 0
        for lc in self.leg_controllers:
            for j in lc.joints:
                j.apply_effort(-torques[i])
                i += 1
