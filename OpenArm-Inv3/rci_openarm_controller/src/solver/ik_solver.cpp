#include "rci_openarm_controller/solver/ik_solver.hpp"

using namespace pinocchio;


namespace rci_ik_solver
{
    IkSolver::IkSolver(int nq, int nv, double dt)
    : nq_(nq), nv_(nv), dt_(dt)
    {
        Kp_.resize(6);
        Kd_.resize(6);
        Kp_ << 90, 90, 90, 90, 90, 90;
        Kd_ << 40, 40, 40, 30, 30, 30;

        // 리미트 초기화 (값이 안 들어올 경우를 대비해 무한대로 설정)
        // 실제로는 set_joint_limits가 호출되어야 함
        Eigen::VectorXd inf_limit = Eigen::VectorXd::Constant(nq, 1e10); 
        q_min_list_ = { -inf_limit };
        q_max_list_ = { inf_limit };
    };

    // [추가] Limit 설정 구현
    void IkSolver::set_joint_limits(const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max)
    {
        if (q_min.size() == nq_ && nq_ == 14) {
            int half_nq = nq_ / 2;
            q_min_list_.resize(2);
            q_max_list_.resize(2);
            q_min_list_[0] = q_min.head(half_nq);
            q_min_list_[1] = q_min.tail(half_nq);
            q_max_list_[0] = q_max.head(half_nq);
            q_max_list_[1] = q_max.tail(half_nq);
        } else {
            q_min_list_.resize(1);
            q_max_list_.resize(1);
            q_min_list_[0] = q_min;
            q_max_list_[0] = q_max;
        }
    }

    void IkSolver::update_parameter(std::vector<Eigen::MatrixXd> jacobs, Eigen::VectorXd q, Eigen::VectorXd v)
    {
        assert((jacobs.size() == 1 || jacobs.size() == 2) && "robot must be single/dual arm");
        q_list_.resize(jacobs.size());
        v_list_.resize(jacobs.size());
        jacob_list_.resize(jacobs.size());

        jacob_list_[0] = jacobs[0];
        if (jacobs.size() == 2)
        {
            jacob_list_[1] = jacobs[1];

            q_list_[0] = q.head(nq_/2);
            q_list_[1] = q.tail(nq_/2);
            v_list_[0] = v.head(nv_/2);
            v_list_[1] = v.tail(nv_/2);
        }
        else{
            q_list_[0] = q;
            v_list_[0] = v;
        }
    }

    std::vector<Eigen::VectorXd> IkSolver::compute_ikvel(std::vector<pinocchio::SE3> target, std::vector<pinocchio::SE3> oMi)
    {
        std::vector<Eigen::VectorXd> qdes_list;

        // [진동 억제 파라미터]
        double damping_lambda = 0.05; // DLS 댐핑 계수
        double null_gain = 1.0;       // 자세 유지 강도

        for(size_t i=0; i < jacob_list_.size(); ++i)
        {
            SE3 target_pose = target[i];
            SE3 current_pose = oMi[i];

            // 1. Error Calculation
            SE3 dMi = current_pose.inverse() * target_pose;
            Eigen::VectorXd dMi_6d = pinocchio::log6(dMi).toVector(); 
            Eigen::VectorXd des_vel = Kp_.cwiseProduct(dMi_6d);

            // 2. Jacobian Inverse using Helper Function (수정됨)
            // math.hpp의 pinv_damped 사용 -> 코드가 훨씬 깔끔해짐
            Eigen::MatrixXd J = jacob_list_[i];
            Eigen::MatrixXd J_inv = rci_utils::pinv_damped(J, damping_lambda);

            // 3. Primary Task
            Eigen::VectorXd qdot_primary = J_inv * des_vel;

            // 4. Null Space Control
            int arm_nq = q_list_[i].size();
            Eigen::VectorXd q_default = Eigen::VectorXd::Zero(arm_nq); 
            Eigen::VectorXd q_diff = (q_default - q_list_[i]);
            
            Eigen::MatrixXd I = Eigen::MatrixXd::Identity(arm_nq, arm_nq);
            Eigen::MatrixXd N = I - J_inv * J; // Null Space Projector
            
            Eigen::VectorXd qdot_null = N * (null_gain * q_diff);

            // 5. Final Velocity
            Eigen::VectorXd qdot_total = qdot_primary + qdot_null;

            // 6. Integration
            Eigen::VectorXd qdes = q_list_[i] + qdot_total * dt_;

            // 7. Joint Limit Clamping
            if (i < q_min_list_.size()) {
                qdes = qdes.cwiseMax(q_min_list_[i]).cwiseMin(q_max_list_[i]);
            }

            qdes_list.push_back(qdes);
        }

        return qdes_list;
    }

}
