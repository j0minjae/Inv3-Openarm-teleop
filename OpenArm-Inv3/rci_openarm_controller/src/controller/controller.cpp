#include "rci_openarm_controller/controller/controller.hpp"

namespace rci_controller
{
    OpenArmController::OpenArmController(
        rclcpp::Clock::SharedPtr clock,
        std::shared_ptr<rci_robot::OpenArmWrapper> robot,
        bool is_reduced,
        const std::string & eef_name):
     clock_(clock), robot_(robot), single_arm_mode_(!eef_name.empty()), eef_name_(eef_name)
    {
        model_ = robot_->model(is_reduced);
        data_ = robot_->data(is_reduced);

        if (single_arm_mode_)
        {
            robot_->regist_single_eef(eef_name_);
        }
        else
        {
            std::vector<std::string> dual_eef = {"openarm_left_joint7", "openarm_right_joint7"};
            robot_->regist_dual_eef(dual_eef);
        }

        // Solver
        ik_solver_ = std::make_shared<rci_ik_solver::IkSolver>(model_.nq, model_.nv, 0.01);

        // Pinocchio Model은 lowerPositionLimit, upperPositionLimit 벡터를 가지고 있습니다.
        Eigen::VectorXd q_min = model_.lowerPositionLimit;
        Eigen::VectorXd q_max = model_.upperPositionLimit;

        // IK Solver에 전달
        ik_solver_->set_joint_limits(q_min, q_max);

        // Trajectory
        se3_traj_l_ = std::make_shared<rci_trajectory::SE3CubicTrajectory>("Cubic_SE3_Traj_left");
        se3_traj_r_ = std::make_shared<rci_trajectory::SE3CubicTrajectory>("Cubic_SE3_Traj_right");

        q_.setZero(model_.nq); v_.setZero(model_.nq);
        traj_init_ = true;
    }

    void OpenArmController::update_controller(Eigen::VectorXd q, Eigen::VectorXd v)
    {
        q_ = q;
        v_ = v;

        robot_->compute_all_terms(data_, q, v, true);
        
        // dual_oMi_ = robot_->compute_dual_oMi(data_, model_, true);
        // TEST (월드 좌표계 기준으로 제어. 나중에 카메라 기준으로 제어해야 해서 true로 바꾸면
        // wrapper의 head_se3_ 값이 실제 카메라 위치와 일치하는 지 확인 필요)
        if (single_arm_mode_)
        {
            dual_oMi_ = robot_->compute_single_oMi(data_, model_, false);
            dual_jacob_ = {robot_->compute_single_jacobian_local(data_, model_)};
        }
        else
        {
            dual_oMi_ = robot_->compute_dual_oMi(data_, model_, false);
            dual_jacob_ = robot_->compute_dual_jacobian_local(data_, model_);
        }
    }

    std::pair<std::vector<Eigen::VectorXd>, bool> OpenArmController::init_teleop(std::vector<pinocchio::SE3> target)
    {
        assert((target.size() == 1 || target.size() == 2) && "target must be single/dual");
        if (traj_init_)
        {
            pinocchio::SE3 goal_l = target[0];
            rclcpp::Duration duration = rclcpp::Duration::from_seconds(1.0);

            se3_traj_l_ -> SetStartTime(clock_->now());
            se3_traj_l_ -> SetDuration(duration);
            se3_traj_l_ -> SetGoalSample(goal_l);
            se3_traj_l_ -> SetInitSample(dual_oMi_[0]);

            if (target.size() == 2)
            {
                pinocchio::SE3 goal_r = target[1];
                se3_traj_r_ -> SetStartTime(clock_->now());
                se3_traj_r_ -> SetDuration(duration);
                se3_traj_r_ -> SetGoalSample(goal_r);
                se3_traj_r_ -> SetInitSample(dual_oMi_[1]);
            }
            traj_init_ = false;
        }
        se3_traj_l_ -> SetCurrentTime(clock_->now());
        pinocchio::SE3 target_l = se3_traj_l_ -> computeNext();

        std::vector<pinocchio::SE3> c_target = {target_l};
        if (target.size() == 2)
        {
            se3_traj_r_ -> SetCurrentTime(clock_->now());
            pinocchio::SE3 target_r = se3_traj_r_ -> computeNext();
            c_target.push_back(target_r);
        }

        ik_solver_->update_parameter(dual_jacob_, q_, v_);
        auto qdes_list = ik_solver_ -> compute_ikvel(c_target, dual_oMi_);
        bool is_finished = rci_utils::check_reach(target, dual_oMi_);

        if(is_finished)
            traj_init_ = true;
        return std::make_pair(qdes_list, is_finished);
        
    }

    std::vector<Eigen::VectorXd> OpenArmController::teleop(std::vector<pinocchio::SE3> target)
    {
        assert((target.size() == 1 || target.size() == 2) && "target must be single/dual");


        ik_solver_->update_parameter(dual_jacob_, q_, v_);
        auto qdes_list = ik_solver_ -> compute_ikvel(target, dual_oMi_);
        // bool is_finished = rci_utils::check_reach(target, dual_oMi_);

        // if(is_finished)
        //     traj_init_ = true;
        return qdes_list;
    }
}
