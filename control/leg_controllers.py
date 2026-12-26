import numpy as np
from physics import utils
from system import joint
from control.transform import Transform

class SupportingLegController():

    def __init__(self, joints: list[joint.Joint], foot_radius, foot_anchor):
        self.joints = joints
        self.links = [j.child for j in joints]
        self.links.append(joints[-1].parent)

        self.foot_radius = foot_radius
        
        self.n_joints = len(joints)
        self.n_links = len(self.links)
        self.state_size = 3 + self.n_joints
        
        self.link_transforms = [Transform(foot_anchor)] # type: list[Transform]
        for j in self.joints:
            self.link_transforms.append(
                Transform(j.anchor_parent)
            )

        self.chain_transforms = [] # type: list[Transform]
        for i, j in enumerate(self.joints):
            self.chain_transforms.append(
                self.link_transforms[i] * Transform(-j.anchor_child, j.offset)
            )
        
        self.state_velocities = np.zeros((self.state_size,))

        self.chain_frames_jacobians = [np.zeros((2, self.state_size)) for _ in range(self.state_size)]
        self.chain_frames_jacobian_derivatives = [np.zeros((2, self.state_size)) for _ in range(self.state_size)]

        self.link_jacobians = [np.zeros((2, self.state_size)) for _ in range(self.n_links)]
        self.link_jacobian_derivatives = [np.zeros((2, self.state_size)) for _ in range(self.n_links)]

        self.rotation_jacobians = [np.zeros((1, self.state_size)) for _ in range(self.n_links)]
        self.rotation_jacobian_derivatives = [np.zeros((1, self.state_size)) for _ in range(self.n_links)]

        self.inertia = np.zeros((self.state_size, self.state_size))
        self.cc_matrix = np.zeros((self.state_size, self.state_size))

        self.gravity_efforts = np.zeros((self.state_size,))

        self.kinematic_constraints_leg_mat = np.zeros((0,self.state_size))
        self.kinematic_constraints_body_mat = np.zeros((0,3))
        self.kinematic_constraints_vec = np.zeros((0,))

        self.dynamic_constraints_freedom_mat = np.zeros((3,0))
        self.dynamic_constraints_body_mat = np.zeros((3,3))
        self.dynamic_constraints_vec = np.zeros((3,))

    def update_matrices(self):
        # Frames
        chain_frames = [Transform()] # type: list[Transform]
        link_frames = [] # type: list[Transform]
        foot_frame = Transform(angle=-self.links[0].theta)
        curr_frame = foot_frame
        for i in range(self.n_joints):
            link_frames.append(curr_frame * self.link_transforms[i])
            curr_frame *= self.chain_transforms[i]
            chain_frames.append(curr_frame)
            curr_frame *= Transform(angle=self.joints[i].get_angle())
        link_frames.append(curr_frame * self.link_transforms[-1])

        # State velocities
        self.state_velocities[0:2] = (self.links[0].lin_vel # WARNING: requires knowing the velocity of the foot
                                      + foot_frame.derivative("angle", link_frames[0])[:2] * self.links[0].w)
        self.state_velocities[2] = self.links[0].w
        for i, j in enumerate(self.joints):
            self.state_velocities[3+i] = j.parent.w - j.child.w

        # Jacobians
        for i, cf in enumerate(chain_frames[1:]):
            derivative = cf.derivative("x", chain_frames[0])
            self.chain_frames_jacobians[i][:,0] = derivative[:2]
            derivative = cf.derivative("y", chain_frames[0])
            self.chain_frames_jacobians[i][:,1] = derivative[:2]
            derivative = cf.derivative("angle", chain_frames[0])
            self.chain_frames_jacobians[i][:,2] = derivative[:2]
            for j, jf in enumerate(chain_frames[1:i+1]):
                derivative = cf.derivative("angle", jf)
                self.chain_frames_jacobians[i][:,3+j] = derivative[:2]

        for i, lf in enumerate(link_frames):
            derivative = lf.derivative("x", chain_frames[0])
            self.link_jacobians[i][:,0] = derivative[:2]
            self.rotation_jacobians[i][0,0] = derivative[2]
            derivative = lf.derivative("y", chain_frames[0])
            self.link_jacobians[i][:,1] = derivative[:2]
            self.rotation_jacobians[i][0,1] = derivative[2]
            derivative = lf.derivative("angle", chain_frames[0])
            self.link_jacobians[i][:,2] = derivative[:2]
            self.rotation_jacobians[i][0,2] = derivative[2]
            for j, jf in enumerate(chain_frames[1:i+1]):
                derivative = lf.derivative("angle", jf)
                self.link_jacobians[i][:,3+j] = derivative[:2]
                self.rotation_jacobians[i][0,3+j] = derivative[2]

        # Frames' velocities
        chain_frames_velocities = [self.state_velocities[0:2]]
        for i in range(self.n_joints):
            chain_frames_velocities.append(self.chain_frames_jacobians[i] @ self.state_velocities)

        # Jacobians' derivatives 
        for i in range(self.n_joints):
            for j in range(i+1):
                self.chain_frames_jacobian_derivatives[i][:,2+j] = (
                    np.array([[0, -1], [1, 0]])
                    @ (chain_frames_velocities[i+1]
                       - chain_frames_velocities[j])
                )

        for i in range(self.n_links):
            for j in range(i+1):
                self.link_jacobian_derivatives[i][:,2+j] = (
                    np.array([[0, -1], [1, 0]])
                    @ ((self.link_jacobians[i] @ self.state_velocities)
                       - chain_frames_velocities[j])
                )
                self.rotation_jacobian_derivatives[i][0,2+j] = 0.0
        
        # Inertia
        self.inertia = np.zeros((self.state_size, self.state_size))
        for i in range(self.n_links-1):
            self.inertia += (self.link_jacobians[i].T @ self.link_jacobians[i] * self.links[i].mass
                             + self.rotation_jacobians[i].T @ self.rotation_jacobians[i] * self.links[i].moi)
        
        # Centrifugal and Coriolis Effects
        self.cc_matrix = np.zeros((self.state_size, self.state_size))
        for i in range(self.n_links-1):
            self.cc_matrix += (self.link_jacobians[i].T @ self.link_jacobian_derivatives[i] * self.links[i].mass
                               + self.rotation_jacobians[i].T @ self.rotation_jacobian_derivatives[i] * self.links[i].moi)
        
        # Gravity Efforts
        self.gravity_efforts = np.zeros((self.state_size,))
        for i in range(self.n_links-1):
            self.gravity_efforts += self.link_jacobians[i].T @ utils.gravity * self.links[i].mass

        # Kinematic Constraints
        self.kinematic_constraints_leg_mat = np.vstack((self.link_jacobians[-1],
                                                        self.rotation_jacobians[-1]))
        self.kinematic_constraints_body_mat = np.eye(3)
        self.kinematic_constraints_vec = -np.vstack((self.link_jacobian_derivatives[-1],
                                                     self.rotation_jacobian_derivatives[-1])) @ self.state_velocities

        self.kinematic_constraints_leg_mat = np.vstack((self.kinematic_constraints_leg_mat, # WARNING: assumes horizontal floor
                                                        np.hstack((np.eye(2), self.foot_radius * np.array(([[1], [0]])), np.zeros((2, self.n_joints))))))
        self.kinematic_constraints_body_mat = np.vstack((self.kinematic_constraints_body_mat,
                                                         np.zeros((2,3))))
        self.kinematic_constraints_vec = np.concatenate((self.kinematic_constraints_vec,
                                                         np.zeros((2,))))

        self.kinematic_constraints_leg_mat_inv = np.linalg.pinv(self.kinematic_constraints_leg_mat)

        # Dynamic Constraints
        foot_wrench_constraint_mat = np.vstack((np.eye(2), self.foot_radius * np.array(([[1, 0]]))))
        foot_jac_t_inv = np.linalg.inv(np.vstack((self.link_jacobians[-1], self.rotation_jacobians[-1]))[:,:3].T)

        self.dynamic_constraints_freedom_mat = foot_jac_t_inv @ foot_wrench_constraint_mat
        self.dynamic_constraints_body_mat = -foot_jac_t_inv @ self.inertia[:3,:] @ self.kinematic_constraints_leg_mat_inv @ self.kinematic_constraints_body_mat
        self.dynamic_constraints_vec = foot_jac_t_inv @ (self.gravity_efforts[:3]
                                                         - self.inertia[:3,:] @ self.kinematic_constraints_leg_mat_inv @ self.kinematic_constraints_vec
                                                         - self.cc_matrix[:3,:] @ self.state_velocities)

    def update(self, body_wrench_ref, body_acc_ref): # check notes for explanations of these formulas
        # self.update_matrices()

        state_acc_ref = self.kinematic_constraints_leg_mat_inv @ (self.kinematic_constraints_body_mat @ body_acc_ref + self.kinematic_constraints_vec)
        efforts = (self.inertia @ state_acc_ref + self.cc_matrix @ self.state_velocities
                   + np.vstack((self.link_jacobians[-1], self.rotation_jacobians[-1])).T @ body_wrench_ref
                   - self.gravity_efforts)
        
        # TODO: remove; this ignores the torque ref and allows the base to spin while keeping the center of mass in place
        # body_torque_ref = np.array([self.gravity_efforts[0] - np.dot(self.link_jacobians[-1][:,0], body_force_ref)])
        
        # TODO: remove; this projects the provided references in the allowed space
        # body_wrench_ref = np.block([body_force_ref, body_torque_ref]).reshape((3,1))
        # J_constraints = -np.block([[self.link_jacobians[-1][:,0:1]], [self.rotation_jacobians[-1][:,0:1]]])
        # J_constraints_T = np.transpose(J_constraints)
        # k_constraints = np.array([-self.gravity_efforts[0]]).reshape((1,1))
        # body_wrench_ref += np.matmul(np.matmul(
        #     J_constraints,
        #     np.linalg.inv(np.matmul(J_constraints_T, J_constraints))),
        #     k_constraints - np.matmul(J_constraints_T, body_wrench_ref))
        # body_force_ref = body_wrench_ref[:2,0]
        # body_torque_ref = body_wrench_ref[2:,0]

        # body_efforts = - (self.link_jacobians[-1].T @ body_force_ref + self.rotation_jacobians[-1].T @ body_torque_ref)
        # body_efforts = - np.vstack((self.link_jacobians[-1], self.rotation_jacobians[-1])).T @ body_wrench_ref
        
        # joint_efforts = self.gravity_efforts + body_efforts # in theory joint_efforts = - gravity_efforts - body_efforts, but joint_efforts holds the negatives of the torques to apply; this way, it holds the actual torques to apply
        for i in range(len(self.joints)):
            self.joints[i].apply_effort(-efforts[3+i])

        # print(joint_efforts) # TODO: only here for debugging
