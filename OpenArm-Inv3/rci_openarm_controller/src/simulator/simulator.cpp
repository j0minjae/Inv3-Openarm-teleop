#include "rci_openarm_controller/simulator/simulator.hpp"

pinocchio::SE3 goal_l, goal_r;

namespace rci_simulator
{
    OpenArm_Simulator::OpenArm_Simulator()
    : Node("rci_openarm_simulator")
    {
        // Robot Path
        std::string pkg_path = ament_index_cpp::get_package_share_directory("openarm_description");
        std::string urdf_path = "/urdf/robot/v10.urdf";

        std::vector<std::string> pkg_dir;
        pkg_dir.push_back(pkg_path);
        std::string urdf_file_name = pkg_dir[0] + urdf_path;

        // Robot Wrapper
        robot_ = std::make_shared<rci_robot::OpenArmWrapper>(urdf_file_name, pkg_dir, joint_to_lock_list_);
        nq_ = robot_->nq(true);
        nv_ = robot_->nv(true);

        // Controller
        ctrl_ = std::make_shared<rci_controller::OpenArmController>(this->get_clock(), robot_, true);

        // 10ms == 100Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(10), std::bind(&OpenArm_Simulator::ctrl_timer, this));

        // Publisher
        publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/mujoco_ctrl", 10);
        oMi_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/rci_teleop_simulator/eef_pose", 10);
        target_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/rci_teleop_simulator/target_pose", 10);

        // Subscirber
        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("/mujoco/joint_states", 10,std::bind(&OpenArm_Simulator::joint_state_callback, this, std::placeholders::_1));
        // ar_sensor_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>("/rci_openarm_manager/ar_sensor_pose", 10,std::bind(&OpenArm_Simulator::ar_sensor_callback, this, std::placeholders::_1));

        initialize();

        target_l_ = pinocchio::SE3::Identity();
        target_r_ = pinocchio::SE3::Identity();

        // Test
        init_ = true;

        // [수정] Inverse3 Subscribers (Left & Right)
        inv3_l_ok_ = false;
        inv3_r_ok_ = false;

        // 왼팔 구독
        inv3_left_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "/rci_inverse3/left/tip_pose", 10, 
            std::bind(&OpenArm_Simulator::inv3_left_callback, this, std::placeholders::_1)
        );

        // 오른팔 구독
        inv3_right_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "/rci_inverse3/right/tip_pose", 10, 
            std::bind(&OpenArm_Simulator::inv3_right_callback, this, std::placeholders::_1)
        );
    }

    void OpenArm_Simulator::ctrl_timer()
    {
        // 1. 항상 현재 로봇 상태 업데이트 (그래야 초기 위치를 잡을 수 있음)
        ctrl_->update_controller(q_, v_);
        auto dual_oMi = ctrl_->get_dual_oMi();
        oMi_l_ = dual_oMi[0]; 
        oMi_r_ = dual_oMi[1];

        // 2. 로봇 초기 위치 저장 (프로그램 시작 후 한 번만 실행)
        if(init_)
        {
            init_oMi_l_ = dual_oMi[0];
            init_oMi_r_ = dual_oMi[1];
            init_ = false;
            RCLCPP_INFO(this->get_logger(), "Robot Initial Pose Captured.");
        }

        // 3. [핵심 변경] 둘 중 하나라도 준비되면 제어 시작 (OR 조건)
        if(inv3_l_ok_ || inv3_r_ok_)
        {
            // --- 왼팔 타겟 계산 ---
            pinocchio::SE3 final_target_l;
            if (inv3_l_ok_) {
                final_target_l = target_l_; 
                final_target_l.translation() += init_oMi_l_.translation();
                final_target_l.rotation() = init_oMi_l_.rotation() * final_target_l.rotation();
            } else {
                final_target_l = init_oMi_l_; // 연결 안 됐으면 제자리
            }

            // --- 오른팔 타겟 계산 ---
            pinocchio::SE3 final_target_r;
            if (inv3_r_ok_) {
                final_target_r = target_r_;
                final_target_r.translation() += init_oMi_r_.translation();
                final_target_r.rotation() = init_oMi_r_.rotation() * final_target_r.rotation();
            } else {
                final_target_r = init_oMi_r_; // 연결 안 됐으면 제자리
            }

            // IK 풀기
            std::vector<pinocchio::SE3> target_list = {final_target_l, final_target_r};
            auto qdes_list = ctrl_->teleop(target_list);

            this->publish(qdes_list);

            // [수정] 계산된 최종 타겟을 넘겨줌 (멤버 변수 target_l_은 델타값이므로 이걸 보내면 안 됨)
            this->tracking_publish(final_target_l, final_target_r);
        }
    }


    // [추가] 왼팔 콜백
    void OpenArm_Simulator::inv3_left_callback(geometry_msgs::msg::Pose::SharedPtr msg)
    {
        // 보정 행렬 (설치 방향에 따라 수정 필요할 수 있음. 일단 오른팔과 동일 가정)
        Eigen::MatrixXd handle_calibration = Eigen::MatrixXd::Zero(3, 3);
        handle_calibration(0, 2) = 1;
        handle_calibration(1, 0) = 1;
        handle_calibration(2, 1) = 1;

        pinocchio::SE3 target = pinocchio::SE3::Identity();
        target.translation() = Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z);
        target.rotation() = Eigen::Quaterniond(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z).toRotationMatrix();

        if(!inv3_l_ok_)
        {
            init_target_l_ = target; // 햅틱 장치 초기 위치 저장
            inv3_l_ok_ = true;
        }
        else
        {
            // Delta 계산 (현재 햅틱 - 초기 햅틱)
            target_l_ = target;
            target_l_.translation() -= init_target_l_.translation(); 
            target_l_.translation()(2) *= 1.5; // Z축 스케일링

            // 회전 변환 적용
            target_l_.rotation() = handle_calibration * target_l_.rotation() * handle_calibration.transpose();
        }
    }

    // [수정] 오른팔 콜백 (기존 inv3_tip_callback 이름 변경)
    void OpenArm_Simulator::inv3_right_callback(geometry_msgs::msg::Pose::SharedPtr msg)
    {
        Eigen::MatrixXd handle_calibration = Eigen::MatrixXd::Zero(3, 3);
        handle_calibration(0, 2) = 1;
        handle_calibration(1, 0) = 1;
        handle_calibration(2, 1) = 1;

        pinocchio::SE3 target = pinocchio::SE3::Identity();
        target.translation() = Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z);
        target.rotation() = Eigen::Quaterniond(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z).toRotationMatrix();

        if(!inv3_r_ok_)
        {
            init_target_r_ = target;
            inv3_r_ok_ = true;
        }
        else
        {
            target_r_ = target;
            target_r_.translation() -= init_target_r_.translation(); 
            target_r_.translation()(2) *= 1.5; 

            target_r_.rotation() = handle_calibration * target_r_.rotation() * handle_calibration.transpose();
        }
    }

    void OpenArm_Simulator::joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
    {
        joint_callback_ok_ = true;
        std::copy(msg->position.begin(), msg->position.begin() + nq_, q_.data());
        std::copy(msg->velocity.begin(), msg->velocity.begin() + nv_, v_.data());

    }

    void OpenArm_Simulator::ar_sensor_callback(geometry_msgs::msg::PoseArray::SharedPtr msg)
    {
        // geometry_msgs::msg::Pose head = msg->poses[0];
        // geometry_msgs::msg::Pose l_wrist = msg->poses[1];
        // geometry_msgs::msg::Pose r_wrist = msg->poses[2];

        pinocchio::SE3 head_se3 = pose_msgs_to_se3(msg->poses[0]);
        pinocchio::SE3 lwrist_se3 = pose_msgs_to_se3(msg->poses[1]);
        pinocchio::SE3 rwrist_se3 = pose_msgs_to_se3(msg->poses[2]);

        target_l_ = head_se3.inverse() * lwrist_se3;
        target_r_ = head_se3.inverse() * rwrist_se3;
    }

    void OpenArm_Simulator::initialize()
    {
        q_.setZero(nq_);
        v_.setZero(nv_);
        joint_callback_ok_ = false;
    }

    void OpenArm_Simulator::publish(std::vector<Eigen::VectorXd> qdes_list)
    {
        assert((qdes_list.size() == 1 || qdes_list.size() == 2) && "robot must be single/dual arm");
        int nq_arm = (qdes_list.size() == 1) ? nq_ : nq_ / 2;

        std_msgs::msg::Float64MultiArray msg;
        msg.data.resize(nq_);

        std::copy(qdes_list[0].data(), qdes_list[0].data() + nq_arm, msg.data.begin());
        if (qdes_list.size() == 2)
        {
            std::copy(qdes_list[1].data(), qdes_list[1].data() + nq_arm, msg.data.begin() + nq_arm);
        }

        publisher_->publish(msg);
    }

    void OpenArm_Simulator::tracking_publish(const pinocchio::SE3& t_l, const pinocchio::SE3& t_r)
    {
        // 멤버 변수(target_l_)가 아니라 인자(t_l)를 사용해야 함
        Eigen::VectorXd target_l_6d = pinocchio::log6(t_l).toVector();
        Eigen::VectorXd target_r_6d = pinocchio::log6(t_r).toVector();
        
        Eigen::VectorXd oMi_l_6d = pinocchio::log6(oMi_l_).toVector();
        Eigen::VectorXd oMi_r_6d = pinocchio::log6(oMi_r_).toVector();

        std_msgs::msg::Float64MultiArray msg_target;
        msg_target.data.resize(12);
        std::copy(target_l_6d.data(), target_l_6d.data()+6, msg_target.data.begin());
        std::copy(target_r_6d.data(), target_r_6d.data()+6, msg_target.data.begin()+6);

        std_msgs::msg::Float64MultiArray msg_oMi;
        msg_oMi.data.resize(12);
        std::copy(oMi_l_6d.data(), oMi_l_6d.data()+6, msg_oMi.data.begin());
        std::copy(oMi_r_6d.data(), oMi_r_6d.data()+6, msg_oMi.data.begin()+6);

        target_publisher_->publish(msg_target);
        oMi_publisher_->publish(msg_oMi);
    }
}
