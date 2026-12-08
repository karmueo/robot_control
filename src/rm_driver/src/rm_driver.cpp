// Copyright (c) 2024  RealMan Intelligent Ltd
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include "rm_driver.h"
#include "rm_driver/keepout.hpp"
#include "rm_driver/joint_command.hpp"
#include "rm_driver/active_envelope.hpp"
#include "rm_driver/guarded_dispatch.hpp"
#include <cstdlib>
#include <random>
#include "rm_driver/udp_feedback.hpp"

using namespace std::chrono_literals;

namespace {
// The SDK registers one event callback for all handles in this process.
rm_driver::GuardedDispatch guarded_dispatch;
}

void RmArm::guarded_move(GuardedMove::Request::SharedPtr req, GuardedMove::Response::SharedPtr res)
{
    using rm_driver::require_guard;
    try {
        std::lock_guard<std::mutex> frame_lock(guard_frame_mutex_);
        const auto issued = rclcpp::Time(req->issued).nanoseconds();
        const auto ticket = guarded_dispatch.ticket(issued);
        auto check_time = [&] {
            const auto age = now().nanoseconds() - issued;
            require_guard(age >= 0 && age < 5000000000LL,
                          "stale or stopped guarded request");
        };
        check_time();
        require_guard(std::isfinite(req->timeout_seconds) && req->timeout_seconds > 0,
                      "invalid motion timeout");
        const char *runtime = Rm_Api.rm_api_version();
        require_guard(runtime && std::strcmp(runtime, "1.1.7") == 0, "requires API2 1.1.7 at runtime");
        const bool first = req->connection_id.empty();
        require_guard(first || req->connection_id == guard_connection_, "driver reconnected");
        require_guard(req->speed >= 1 && req->speed <= 50, "invalid speed");
        const double joint_limit[] = {3.1, 2.268, 3.1, 2.355, 3.1, 2.233, 6.28};
        float target[7];
        constexpr double deg = 180.0 / 3.141592653589793;
        for (int i=0; i<7; ++i) {
            require_guard(std::isfinite(req->start_rad[i]) && std::abs(req->target_rad[i]) <= joint_limit[i],
                          "invalid joint value");
            target[i] = req->target_rad[i] * deg;
        }
        rm_arm_current_trajectory_e trajectory{};
        float trajectory_data[7]{};
        require_guard(!Rm_Api.rm_get_arm_current_trajectory(robot_handle, &trajectory, trajectory_data)
                      && trajectory == RM_NO_PLANNING_E, "arm is busy or unreadable");
        rm_driver::verify_installation(Rm_Api, robot_handle, *req);
        rm_driver::ActiveEnvelope envelope{arm_ip_, tcp_port_};
        rm_driver::verify_fence(Rm_Api, robot_handle, *req, first, envelope);
        float measured[7]{};
        require_guard(!Rm_Api.rm_get_joint_degree(robot_handle, measured), "joint readback failed");
        for (int i=0; i<7; ++i)
            require_guard(rm_driver::near(measured[i]/deg, req->start_rad[i], .001),
                          "arm moved since path check");
        int worst_axis = 0, readbacks = 0;
        double worst_error_deg = 0, actual_deg = 0;
        std::chrono::steady_clock::time_point first_read;
        auto confirm_target = [&] {
            if (readbacks++ == 0) first_read = std::chrono::steady_clock::now();
            const int rc = Rm_Api.rm_get_arm_current_trajectory(robot_handle, &trajectory, trajectory_data);
            if (rc) throw std::runtime_error("arrival: trajectory read failed, SDK " + std::to_string(rc));
            require_guard(trajectory == RM_NO_PLANNING_E || trajectory == RM_JOINT_SPACE_PLANNING_E,
                          "arrival: unexpected trajectory type");
            rm_current_arm_state_t state{};
            require_guard(!Rm_Api.rm_get_current_arm_state(robot_handle, &state),
                          "arrival: arm state unreadable");
            require_guard(rm_driver::no_arm_error(state.err), "arrival: controller fault");
            worst_error_deg = 0;
            worst_axis = 0;
            for (int i = 0; i < 7; ++i) {
                require_guard(std::isfinite(state.joint[i]), "arrival: invalid encoder reading");
                const auto error_deg = std::abs(state.joint[i] - req->target_rad[i] * deg);
                if (error_deg > worst_error_deg) {
                    worst_error_deg = error_deg;
                    worst_axis = i;
                }
            }
            actual_deg = state.joint[worst_axis];
            return trajectory == RM_NO_PLANNING_E && worst_error_deg <= .001 * deg;
        };
        auto outcome = guarded_dispatch.execute(
            ticket, robot_handle->id, std::chrono::duration<double>(req->timeout_seconds), check_time,
            [&] { return Rm_Api.rm_movej(robot_handle, target, req->speed, 0, 0, 0); },
            confirm_target, [&] { return Rm_Api.rm_set_arm_stop(robot_handle); },
            [] { return rclcpp::ok(); });
        if (readbacks) {
            const auto elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - first_read).count();
            RCLCPP_INFO(get_logger(), "Guarded MoveJ readback: mode %d, J%d target %.5f actual %.5f "
                        "error %.5f deg, %d reads over %.3f s, confirmed=%d",
                        static_cast<int>(trajectory), worst_axis + 1, target[worst_axis], actual_deg,
                        worst_error_deg, readbacks, elapsed, outcome.success);
        }
        res->success = outcome.success;
        res->motion_state_unknown = outcome.unknown;
        res->reason = outcome.reason;
        res->connection_id = guard_connection_;
        if (!outcome.success)
            RCLCPP_ERROR(get_logger(), "Guarded MoveJ: %s", outcome.reason.c_str());
    } catch (const std::exception &e) {
        res->reason = e.what();
        RCLCPP_ERROR(get_logger(), "Guarded MoveJ: %s", e.what());
    }
}

void RmArm::Arm_MoveJ_Callback(rm_ros_interfaces::msg::Movej::SharedPtr msg)
{
    float joint[7] = {0.0f};
    int v;
    int block;
    int32_t res;
    std_msgs::msg::UInt32 movej_data;
    std_msgs::msg::Bool movej_result;
    int trajectory_connect;
    if (!rm_driver::copy_joint_command(msg->joint, msg->dof, arm_dof_g, RAD_DEGREE, joint))
    {
        RCLCPP_ERROR(get_logger(), "%s rejected joint command: dof=%u, configured=%d, values=%zu",
                     __func__, msg->dof, arm_dof_g, msg->joint.size());
        movej_result.data = false;
        this->MoveJ_Cmd_Result->publish(movej_result);
        return;
    }
    v = msg->speed;
    trajectory_connect = msg->trajectory_connect;
    block = msg->block;
    //res = Rm_Api.Service_Movej_Cmd(m_sockhand, joint, v ,0, trajectory_connect, block);
    res = Rm_Api.rm_movej(robot_handle, joint, v ,0, trajectory_connect, block);
    movej_data.data = res;
    if(movej_data.data == 0)
    {
        movej_result.data = true;
        this->MoveJ_Cmd_Result->publish(movej_result);
    }
    else
    {
        movej_result.data = false;
        this->MoveJ_Cmd_Result->publish(movej_result);
        RCLCPP_INFO (this->get_logger(),"MoveJ error code is %d\n",movej_data.data);
    }
}

void RmArm::Arm_MoveL_Callback(rm_ros_interfaces::msg::Movel::SharedPtr msg)
{
    rm_pose_t pose;
    int v;
    bool block;
    int32_t res;
    std_msgs::msg::UInt32 movel_data;
    std_msgs::msg::Bool movel_result;
    rm_quat_t rec_pose;
    rm_euler_t tarns_euler;
    int trajectory_connect;

    pose.position.x = msg->pose.position.x;
    pose.position.y = msg->pose.position.y;
    pose.position.z = msg->pose.position.z;
    rec_pose.w = msg->pose.orientation.w;
    rec_pose.x = msg->pose.orientation.x;
    rec_pose.y = msg->pose.orientation.y;
    rec_pose.z = msg->pose.orientation.z;
    // tarns_euler = Rm_Api.Service_Algo_Quaternion2Euler(rec_pose);
    tarns_euler = Rm_Api.rm_algo_quaternion2euler(rec_pose);
    pose.euler.rx = tarns_euler.rx;
    pose.euler.ry = tarns_euler.ry;
    pose.euler.rz = tarns_euler.rz;
    v = msg->speed;
    block = msg->block;
    trajectory_connect = msg->trajectory_connect;
    // res = Rm_Api.Service_Movel_Cmd(m_sockhand, pose, v ,0, trajectory_connect, block);
    res = Rm_Api.rm_movel(robot_handle, pose, v ,0, trajectory_connect, block);
    movel_data.data = res;
    if(movel_data.data == 0)
    {
        movel_result.data = true;
        this->MoveL_Cmd_Result->publish(movel_result);
    }
    else
    {
        movel_result.data = false;
        this->MoveL_Cmd_Result->publish(movel_result);
        RCLCPP_INFO (this->get_logger(),"MoveL error code is %d\n",movel_data.data);
    }
}
void RmArm::Arm_MoveL_Offset_Callback(rm_ros_interfaces::msg::Moveloffset::SharedPtr msg)
{
    rm_pose_t pose;
    int v,r;
    bool frame_type,block;
    int32_t res;
    std_msgs::msg::UInt32 movel_data;
    std_msgs::msg::Bool movel_result;
    rm_quat_t rec_pose;
    rm_euler_t tarns_euler;
    int trajectory_connect;
    pose.position.x = msg->pose.position.x;
    pose.position.y = msg->pose.position.y;
    pose.position.z = msg->pose.position.z;
    rec_pose.w = msg->pose.orientation.w;
    rec_pose.x = msg->pose.orientation.x;
    rec_pose.y = msg->pose.orientation.y;
    rec_pose.z = msg->pose.orientation.z;
    tarns_euler = Rm_Api.rm_algo_quaternion2euler(rec_pose);
    pose.euler.rx = tarns_euler.rx;
    pose.euler.ry = tarns_euler.ry;
    pose.euler.rz = tarns_euler.rz;
    v = msg->speed;
    r = msg->r;
    block = msg->block;
    frame_type = msg->frame_type;
    trajectory_connect = msg->trajectory_connect;
    res = Rm_Api.rm_movel_offset(robot_handle, pose, v ,r, trajectory_connect, frame_type, block);
    movel_data.data = res;
    if(movel_data.data == 0)
    {
        movel_result.data = true;
        this->MoveL_offset_Cmd_Result->publish(movel_result);
    }
    else
    {
        movel_result.data = false;
        this->MoveL_offset_Cmd_Result->publish(movel_result);
        RCLCPP_INFO (this->get_logger(),"MoveL error code is %d\n",movel_data.data);
    }
}

void RmArm::Arm_MoveC_Callback(rm_ros_interfaces::msg::Movec::SharedPtr msg)
{
    
    rm_pose_t pose_via, pose_to;
    int v,loop;
    int32_t res;
    std_msgs::msg::UInt32 movec_data;
    std_msgs::msg::Bool movec_result;
    rm_quat_t rec_pose_via, rec_pose_to;
    rm_euler_t tarns_euler_via, tarns_euler_to;
    int trajectory_connect;
    bool block;

    pose_via.position.x = msg->pose_mid.position.x;
    pose_via.position.y = msg->pose_mid.position.y;
    pose_via.position.z = msg->pose_mid.position.z;
    rec_pose_via.w = msg->pose_mid.orientation.w;
    rec_pose_via.x = msg->pose_mid.orientation.x;
    rec_pose_via.y = msg->pose_mid.orientation.y;
    rec_pose_via.z = msg->pose_mid.orientation.z;
    // tarns_euler_via = Rm_Api.Service_Algo_Quaternion2Euler(rec_pose_via);
    tarns_euler_via = Rm_Api.rm_algo_quaternion2euler(rec_pose_via);
    pose_via.euler.rx = tarns_euler_via.rx;
    pose_via.euler.ry = tarns_euler_via.ry;
    pose_via.euler.rz = tarns_euler_via.rz;

    pose_to.position.x = msg->pose_end.position.x;
    pose_to.position.y = msg->pose_end.position.y;
    pose_to.position.z = msg->pose_end.position.z;
    rec_pose_to.w = msg->pose_end.orientation.w;
    rec_pose_to.x = msg->pose_end.orientation.x;
    rec_pose_to.y = msg->pose_end.orientation.y;
    rec_pose_to.z = msg->pose_end.orientation.z;
    // tarns_euler_to = Rm_Api.Service_Algo_Quaternion2Euler(rec_pose_to);
    tarns_euler_to = Rm_Api.rm_algo_quaternion2euler(rec_pose_to);
    pose_to.euler.rx = tarns_euler_to.rx;
    pose_to.euler.ry = tarns_euler_to.ry;
    pose_to.euler.rz = tarns_euler_to.rz;

    v = msg->speed;
    loop = msg->loop;
    block = msg->block;
    trajectory_connect = msg->trajectory_connect;
    // res = Rm_Api.Service_Movec_Cmd(m_sockhand, pose_via, pose_to, v, 0, loop, trajectory_connect, block);
    res = Rm_Api.rm_movec(robot_handle, pose_via, pose_to, v, 0, loop, trajectory_connect, block);
    movec_data.data = res;
    if(movec_data.data == 0)
    {
        movec_result.data = true;
        this->MoveC_Cmd_Result->publish(movec_result);
    }
    else
    {
        movec_result.data = false;
        this->MoveC_Cmd_Result->publish(movec_result);
        RCLCPP_INFO (this->get_logger(),"MoveC error code is %d\n",movec_data.data);
    }
}

void RmArm::Arm_Movej_CANFD_Callback(rm_ros_interfaces::msg::Jointpos::SharedPtr msg)
{
    float joint[7]{};
    bool follow;
    float expand;
    int32_t res;
    int trajectory_mode;
    int radio;
    std_msgs::msg::UInt32 movej_CANFD_data;

    if (!rm_driver::copy_joint_command(msg->joint, msg->dof, arm_dof_g, RAD_DEGREE, joint))
    {
        RCLCPP_ERROR(get_logger(), "%s rejected joint command: dof=%u, configured=%d, values=%zu",
                     __func__, msg->dof, arm_dof_g, msg->joint.size());
        return;
    }

    follow = msg->follow;
    expand = msg->expand * RAD_DEGREE;
    trajectory_mode = trajectory_mode_;
    radio = radio_;
    //std::cout<<"Service_Movej_CANFD_With_Radio is run!!!!"<<std::endl;
    // res = Rm_Api.Service_Movej_CANFD_With_Radio(m_sockhand, joint, follow, expand, trajectory_mode, radio);
    // if(stop_flag == false)
    res = Rm_Api.rm_movej_canfd(robot_handle, joint, follow, expand, trajectory_mode, radio);
    
    movej_CANFD_data.data = res;
    if(movej_CANFD_data.data != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Movej CANFD error code is %d\n",movej_CANFD_data.data);
    }
}

void RmArm::Arm_Movej_CANFD_Custom_Callback(rm_ros_interfaces::msg::Jointposcustom::SharedPtr msg)
{
    float joint[7]{};
    bool follow;
    float expand;
    int32_t res;
    int trajectory_mode;
    int radio;
    std_msgs::msg::UInt32 movej_CANFD_data;

    if (!rm_driver::copy_joint_command(msg->joint, msg->dof, arm_dof_g, RAD_DEGREE, joint))
    {
        RCLCPP_ERROR(get_logger(), "%s rejected joint command: dof=%u, configured=%d, values=%zu",
                     __func__, msg->dof, arm_dof_g, msg->joint.size());
        return;
    }

    follow = msg->follow;
    expand = msg->expand * RAD_DEGREE;
    trajectory_mode = msg->trajectory_mode;
    radio = msg->radio;
    // std::cout<<"Service_Movej_CANFD_Trajectory is run!!!!"<<std::endl;
    // res = Rm_Api.Service_Movej_CANFD_With_Radio(m_sockhand, joint, follow, expand, trajectory_mode, radio);
    res = Rm_Api.rm_movej_canfd(robot_handle, joint, follow, expand, trajectory_mode, radio);

    movej_CANFD_data.data = res;
    if(movej_CANFD_data.data != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Movej CANFD error code is %d\n",movej_CANFD_data.data);
    }
}

void RmArm::Arm_Movep_CANFD_Callback(rm_ros_interfaces::msg::Cartepos::SharedPtr msg)
{
    
    rm_pose_t pose;
    bool follow;
    int32_t res;
    std_msgs::msg::UInt32 movep_CANFD_data;
    rm_quat_t rec_pose;
    rm_euler_t tarns_euler;
    int trajectory_mode;
    int radio;

    pose.position.x = msg->pose.position.x;
    pose.position.y = msg->pose.position.y;
    pose.position.z = msg->pose.position.z;
    rec_pose.w = msg->pose.orientation.w;
    rec_pose.x = msg->pose.orientation.x;
    rec_pose.y = msg->pose.orientation.y;
    rec_pose.z = msg->pose.orientation.z;
    // tarns_euler = Rm_Api.Service_Algo_Quaternion2Euler(rec_pose);
    tarns_euler = Rm_Api.rm_algo_quaternion2euler(rec_pose);
    pose.euler.rx = tarns_euler.rx;
    pose.euler.ry = tarns_euler.ry;
    pose.euler.rz = tarns_euler.rz;
    follow = msg->follow;
    trajectory_mode = trajectory_mode_;
    radio = radio_;

    // res = Rm_Api.Service_Movep_CANFD_With_Radio(m_sockhand, pose, follow, trajectory_mode, radio);
    res = Rm_Api.rm_movep_canfd(robot_handle, pose, follow, trajectory_mode, radio);

    movep_CANFD_data.data = res;
    if(movep_CANFD_data.data != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Movep CANFD error code is %d\n",movep_CANFD_data.data);
    }
}

void RmArm::Arm_Movep_CANFD_Custom_Callback(rm_ros_interfaces::msg::Carteposcustom::SharedPtr msg)
{
    rm_pose_t pose;
    bool follow;
    int32_t res;
    std_msgs::msg::UInt32 movep_CANFD_data;
    rm_quat_t rec_pose;
    rm_euler_t tarns_euler;
    int trajectory_mode;
    int radio;

    pose.position.x = msg->pose.position.x;
    pose.position.y = msg->pose.position.y;
    pose.position.z = msg->pose.position.z;
    rec_pose.w = msg->pose.orientation.w;
    rec_pose.x = msg->pose.orientation.x;
    rec_pose.y = msg->pose.orientation.y;
    rec_pose.z = msg->pose.orientation.z;
    // tarns_euler = Rm_Api.Service_Algo_Quaternion2Euler(rec_pose);
    tarns_euler = Rm_Api.rm_algo_quaternion2euler(rec_pose);
    pose.euler.rx = tarns_euler.rx;
    pose.euler.ry = tarns_euler.ry;
    pose.euler.rz = tarns_euler.rz;
    follow = msg->follow;
    trajectory_mode = msg->trajectory_mode;
    radio = msg->radio;
    std::cout<<"Service_Movep_CANFD_Trajectory is run!!!!"<<std::endl;
    // res = Rm_Api.Service_Movep_CANFD_With_Radio(m_sockhand, pose, follow, trajectory_mode, radio);
    res = Rm_Api.rm_movep_canfd(robot_handle, pose, follow, trajectory_mode, radio);
    movep_CANFD_data.data = res;
    if(movep_CANFD_data.data != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Movep CANFD error code is %d\n",movep_CANFD_data.data);
    }
}

void RmArm::Arm_MoveJ_P_Callback(rm_ros_interfaces::msg::Movejp::SharedPtr msg)
{
    
    rm_pose_t pose;
    int v;
    bool block;
    int32_t res;
    std_msgs::msg::UInt32 movej_p_data;
    std_msgs::msg::Bool movej_p_result;
    rm_quat_t rec_pose;
    rm_euler_t tarns_euler;
    int trajectory_connect;

    pose.position.x = msg->pose.position.x;
    pose.position.y = msg->pose.position.y;
    pose.position.z = msg->pose.position.z;
    rec_pose.w = msg->pose.orientation.w;
    rec_pose.x = msg->pose.orientation.x;
    rec_pose.y = msg->pose.orientation.y;
    rec_pose.z = msg->pose.orientation.z;
    // tarns_euler = Rm_Api.Service_Algo_Quaternion2Euler(rec_pose);
    tarns_euler = Rm_Api.rm_algo_quaternion2euler(rec_pose);
    pose.euler.rx = tarns_euler.rx;
    pose.euler.ry = tarns_euler.ry;
    pose.euler.rz = tarns_euler.rz;
    v = msg->speed;
    trajectory_connect = msg->trajectory_connect;
    block = msg->block;
    // res = Rm_Api.Service_Movej_P_Cmd(m_sockhand, pose, v ,0, trajectory_connect, block);
    res = Rm_Api.rm_movej_p(robot_handle, pose, v ,0, trajectory_connect, block);
    movej_p_data.data = res;
    if(movej_p_data.data == 0)
    {
        movej_p_result.data = true;
        this->MoveJ_P_Cmd_Result->publish(movej_p_result);
    }
    else
    {
        movej_p_result.data = false;
        this->MoveJ_P_Cmd_Result->publish(movej_p_result);
        RCLCPP_INFO (this->get_logger(),"Movej_p error code is %d\n",movej_p_data.data);
    }
}

int RmArm::stop_motion()
{
    return guarded_dispatch.stop(now().nanoseconds(), [&] {
        return Rm_Api.rm_set_arm_stop(robot_handle);
    });
}

void RmArm::set_initial_pose(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res)
{
    float joints[7]{};
    int rc = Rm_Api.rm_get_joint_degree(robot_handle, joints);
    if (rc != 0) {
        res->message = "Could not read current joints, SDK " + std::to_string(rc);
        return;
    }
    for (int axis = 0; axis < arm_dof_g; ++axis) {
        if (!std::isfinite(joints[axis])) {
            res->message = "Invalid current joint angle";
            return;
        }
    }
    rc = Rm_Api.rm_set_init_pose(robot_handle, joints);
    res->success = rc == 0;
    res->message = res->success ? "Initial pose saved" : "Could not save initial pose, SDK " + std::to_string(rc);
}

void RmArm::return_home(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res)
{
    try {
        const auto ticket = guarded_dispatch.ticket(now().nanoseconds());
        float target[7]{};
        const int rc = Rm_Api.rm_get_init_pose(robot_handle, target);
        if (rc != 0) {
            res->message = "Could not read initial pose, SDK " + std::to_string(rc);
            return;
        }
        for (int axis = 0; axis < arm_dof_g; ++axis)
            rm_driver::require_guard(std::isfinite(target[axis]), "Invalid initial joint angle");
        auto confirm = [&] {
            float actual[7]{};
            rm_driver::require_guard(!Rm_Api.rm_get_joint_degree(robot_handle, actual), "Joint readback failed");
            for (int axis = 0; axis < arm_dof_g; ++axis) {
                if (!rm_driver::near(actual[axis], target[axis], 0.1)) return false;
            }
            return true;
        };
        const auto outcome = guarded_dispatch.execute(
            ticket, robot_handle->id, 120s, [] {},
            [&] { return Rm_Api.rm_movej(robot_handle, target, 20, 0, 0, 0); },
            confirm, [&] { return Rm_Api.rm_set_arm_stop(robot_handle); },
            [] { return rclcpp::ok(); });
        res->success = outcome.success;
        res->message = res->success ? "Initial pose reached" : outcome.reason;
    } catch (const std::exception &error) {
        res->message = error.what();
    }
}

void RmArm::Arm_Move_Stop_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    // bool block;
    int32_t res;
    std_msgs::msg::UInt32 move_stop_data;
    std_msgs::msg::Bool move_stop_result;

    // block = msg->data;
    // res = Rm_Api.Service_Move_Stop_Cmd(m_sockhand, block);
    res = stop_motion();
    move_stop_data.data = res;
    // stop_flag = true;
    if(move_stop_data.data == 0)
    {
        move_stop_result.data = true;
        this->Move_Stop_Cmd_Result->publish(move_stop_result);
    }
    else
    {
        move_stop_result.data = false;
        this->Move_Stop_Cmd_Result->publish(move_stop_result);
        RCLCPP_INFO (this->get_logger(),"Move stop error code is %d\n",move_stop_data.data);
    }
}

void RmArm::Pause_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    // bool block;
    int32_t res;
    std_msgs::msg::Bool pause_result;

    // block = msg->data;
    // res = Rm_Api.Service_Move_Stop_Cmd(m_sockhand, block);
    res = Rm_Api.rm_set_arm_pause(robot_handle);
    if(res == 0)
    {
        pause_result.data = true;
        this->Arm_Pause_Cmd_Result->publish(pause_result);
    }
    else
    {
        pause_result.data = false;
        this->Arm_Pause_Cmd_Result->publish(pause_result);
        RCLCPP_INFO (this->get_logger(),"Move stop error code is %d\n",res);
    }
}

void RmArm::Set_Arm_Continue_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    // bool block;
    int32_t res;
    std_msgs::msg::Bool rm_set_arm_continue_result;

    // block = msg->data;
    // res = Rm_Api.Service_Move_Stop_Cmd(m_sockhand, block);
    res = Rm_Api.rm_set_arm_continue(robot_handle);
    if(res == 0)
    {
        rm_set_arm_continue_result.data = true;
        this->Set_Arm_Continue_Cmd_Result->publish(rm_set_arm_continue_result);
    }
    else
    {
        rm_set_arm_continue_result.data = false;
        this->Set_Arm_Continue_Cmd_Result->publish(rm_set_arm_continue_result);
        RCLCPP_INFO (this->get_logger(),"Rm_set_arm_continue error code is %d\n",res);
    }
}

void RmArm::Arm_Emergency_Stop_Callback(const rm_ros_interfaces::msg::Stop::SharedPtr msg)
{
    // copy = msg;
    int32_t res;
    bool state;
    state = msg->state;
    std_msgs::msg::UInt32 move_stop_data;
    std_msgs::msg::Bool move_stop_result;
    auto set_emergency_stop = [&] { return Rm_Api.rm_set_arm_emergency_stop(robot_handle, state); };
    res = state ? guarded_dispatch.stop(now().nanoseconds(), set_emergency_stop) : set_emergency_stop();
    move_stop_data.data = res;
    if(move_stop_data.data == 0)
    {
        move_stop_result.data = true;
        this->Arm_Emergency_Stop_Cmd_Result->publish(move_stop_result);
    }
    else
    {
        move_stop_result.data = false;
        this->Arm_Emergency_Stop_Cmd_Result->publish(move_stop_result);
        RCLCPP_INFO (this->get_logger(),"Emergency stop error code is %d\n",move_stop_data.data);
    }
}


void RmArm::Set_Joint_Teach_Callback(rm_ros_interfaces::msg::Jointteach::SharedPtr msg)
{
    int num;
    int direction;
    int v;
    // bool block;
    int32_t res;
    std_msgs::msg::UInt32 joint_teach_data;
    std_msgs::msg::Bool joint_teach_result;

    num = msg->num;
    direction = msg->direction;
    v = msg->speed;
    // block = msg->block;

    // res = Rm_Api.Service_Joint_Teach_Cmd(m_sockhand, num, direction, v , block);
    res = Rm_Api.rm_set_joint_teach(robot_handle, num, direction, v);
    joint_teach_data.data = res;
    if(joint_teach_data.data == 0)
    {
        joint_teach_result.data = true;
        this->Set_Joint_Teach_Cmd_Result->publish(joint_teach_result);
    }
    else
    {
        joint_teach_result.data = false;
        this->Set_Joint_Teach_Cmd_Result->publish(joint_teach_result);
        RCLCPP_INFO (this->get_logger(),"Joint_Teach error code is %d\n",joint_teach_data.data);
    }
}

void RmArm::Set_Pos_Teach_Callback(rm_ros_interfaces::msg::Posteach::SharedPtr msg)
{
    int type;
    int direction;
    int v;
    // bool block;
    int32_t res;
    std_msgs::msg::UInt32 pos_teach_data;
    std_msgs::msg::Bool pos_teach_result;

    type = msg->type;
    direction = msg->direction;
    v = msg->speed;
    // block = msg->block;

    // res = Rm_Api.Service_Pos_Teach_Cmd(m_sockhand, (POS_TEACH_MODES)type, direction, v , block);
    res = Rm_Api.rm_set_pos_teach(robot_handle, (rm_pos_teach_type_e)type, direction, v);
    pos_teach_data.data = res;
    if(pos_teach_data.data == 0)
    {
        pos_teach_result.data = true;
        this->Set_Pos_Teach_Cmd_Result->publish(pos_teach_result);
    }
    else
    {
        pos_teach_result.data = false;
        this->Set_Pos_Teach_Cmd_Result->publish(pos_teach_result);
        RCLCPP_INFO (this->get_logger(),"Pos_Teach error code is %d\n",pos_teach_data.data);
    }
}

void RmArm::Set_Ort_Teach_Callback(rm_ros_interfaces::msg::Ortteach::SharedPtr msg)
{
    int type;
    int direction;
    int v;
    // bool block;
    int32_t res;
    std_msgs::msg::UInt32 ort_teach_data;
    std_msgs::msg::Bool ort_teach_result;

    type = msg->type;
    direction = msg->direction;
    v = msg->speed;
    // block = msg->block;

    // res = Rm_Api.Service_Ort_Teach_Cmd(m_sockhand, (ORT_TEACH_MODES)type, direction, v , block);
    res = Rm_Api.rm_set_ort_teach(robot_handle, (rm_ort_teach_type_e)type, direction, v );
    ort_teach_data.data = res;
    if(ort_teach_data.data == 0)
    {
        ort_teach_result.data = true;
        this->Set_Ort_Teach_Cmd_Result->publish(ort_teach_result);
    }
    else
    {
        ort_teach_result.data = false;
        this->Set_Ort_Teach_Cmd_Result->publish(ort_teach_result);
        RCLCPP_INFO (this->get_logger(),"Ort_Teach error code is %d\n",ort_teach_data.data);
    }
}

void RmArm::Set_Stop_Teach_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    // bool block;
    int32_t res;
    std_msgs::msg::UInt32 stop_teach_data;
    std_msgs::msg::Bool stop_teach_result;

    // block = msg->data;

    // res = Rm_Api.Service_Teach_Stop_Cmd(m_sockhand, block);
    res = Rm_Api.rm_set_stop_teach(robot_handle);
    stop_teach_data.data = res;
    if(stop_teach_data.data == 0)
    {
        stop_teach_result.data = true;
        this->Set_Stop_Teach_Cmd_Result->publish(stop_teach_result);
    }
    else
    {
        stop_teach_result.data = false;
        this->Set_Stop_Teach_Cmd_Result->publish(stop_teach_result);
        RCLCPP_INFO (this->get_logger(),"Stop_Teach error code is %d\n",stop_teach_data.data);
    }
}


void RmArm::Arm_Get_Realtime_Push_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    rm_ros_interfaces::msg::Setrealtimepush Setrealtime_msg;
    copy = msg;
    rm_realtime_push_config_t config;
    // res = Rm_Api.Service_Get_Realtime_Push(m_sockhand, &config);
    res = Rm_Api.rm_get_realtime_push(robot_handle, &config);
    if(res == 0)
    {
        Setrealtime_msg.cycle = config.cycle;
        Setrealtime_msg.port = config.port;
        Setrealtime_msg.force_coordinate = config.force_coordinate;
        Setrealtime_msg.ip = config.ip;
        Setrealtime_msg.hand_enable = config.custom_config.hand_state;
        Setrealtime_msg.joint_speed_enable = config.custom_config.joint_speed;
        Setrealtime_msg.lift_state_enable = config.custom_config.lift_state;
        Setrealtime_msg.expand_state_enable = config.custom_config.expand_state;
        Setrealtime_msg.arm_current_status_enable = config.custom_config.arm_current_status;
        Setrealtime_msg.aloha_state_enable = config.custom_config.aloha_state;
        Setrealtime_msg.plus_base_enable = config.custom_config.plus_base;
        Setrealtime_msg.plus_state_enable = config.custom_config.plus_state;
        this->Get_Realtime_Push_Result->publish(Setrealtime_msg);
    }
    else
    RCLCPP_INFO (this->get_logger(),"The get_realtime_push error code is %d\n",res);
}

void RmArm::Arm_Set_Realtime_Push_Callback(const rm_ros_interfaces::msg::Setrealtimepush::SharedPtr msg)
{
    rm_realtime_push_config_t config{};
    std_msgs::msg::Bool result;
    if (!rm_driver::set_udp_address(config, msg->ip)) {
        RCLCPP_ERROR(this->get_logger(), "Rejected realtime push: ip must be an IPv4 address");
        result.data = false;
        this->Set_Realtime_Push_Result->publish(result);
        return;
    }

    config.port = msg->port;
    config.cycle = msg->cycle;
    config.force_coordinate = msg->force_coordinate;
    config.enable = true;
    config.custom_config.expand_state = msg->expand_state_enable;
    config.custom_config.hand_state = msg->hand_enable;
    config.custom_config.joint_speed = msg->joint_speed_enable;
    config.custom_config.lift_state = msg->lift_state_enable;
    config.custom_config.arm_current_status = msg->arm_current_status_enable;
    config.custom_config.aloha_state = msg->aloha_state_enable;
    config.custom_config.plus_base = msg->plus_base_enable;
    config.custom_config.plus_state = msg->plus_state_enable;

    const int ret = apply_udp_configuration(config);
    result.data = ret == 0;
    if (!result.data) {
        RCLCPP_ERROR(this->get_logger(), "Failed to configure realtime push: %d", ret);
    }
    this->Set_Realtime_Push_Result->publish(result);
}

int RmArm::apply_udp_configuration(const rm_realtime_push_config_t &config)
{
    return realtime_push_settings.apply(config, [this](const rm_realtime_push_config_t &requested) {
        return Rm_Api.rm_set_realtime_push(robot_handle, requested);
    });
}

void RmArm::Set_UDP_Configuration(rm_realtime_push_config_t config)
{
    config.port = udp_port_;
    config.cycle = udp_cycle_ / 5;
    config.force_coordinate = udp_force_coordinate_;
    config.enable = true;
    config.custom_config.hand_state = udp_hand_;
    config.custom_config.joint_speed = udp_joint_speed_state_;
    config.custom_config.lift_state = udp_lift_state_;
    config.custom_config.expand_state = udp_expand_state_;
    config.custom_config.arm_current_status = udp_arm_current_status_state_;
    config.custom_config.aloha_state = udp_aloha_state_;
    config.custom_config.plus_base = udp_rm_plus_base_;
    config.custom_config.plus_state = udp_rm_plus_state_;
    config = realtime_push_settings.for_connection(config);
    const int ret = apply_udp_configuration(config);
    if (ret == 0) {
        RCLCPP_INFO(this->get_logger(), "UDP feedback configured for %s:%d every %d ms",
                    config.ip, config.port, config.cycle * 5);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to configure UDP feedback: %d", ret);
    }
}

void RmArm::Get_Arm_Version()
{
    // ArmSoftwareInfo arm_software_info;
    rm_arm_software_version_t arm_software_info;
    force_sensor_version = 0;
    int32_t res;
    //res = Rm_Api.Service_Get_Arm_Software_Info(m_sockhand, &arm_software_info);
    res = Rm_Api.rm_get_arm_software_info(robot_handle, &arm_software_info);
    if(res == 0)
    {
        std::string str = arm_software_info.robot_controller_version;
        // RCLCPP_INFO(this->get_logger(),"robot_controller_version %s\n",str.c_str());
        if(str == "4.0")
        {
            controller_type = 4;
        }
        else
        {
            controller_type = 3;
        }
        const std::string product = rm_driver::sdk_string(arm_software_info.product_version);
        RCLCPP_INFO(this->get_logger(), "product_version = %s", product.c_str());
        force_sensor_version = 1;
        for (size_t i = 0; i < std::min<size_t>(10, product.size()); ++i) {
            if (product[i] == 'F' && (i == 0 || product[i - 1] != 'T')) {
                force_sensor_version = 2;
                break;
            }
        }
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Service_Get_Arm_Software_Version error = %d",res);
    }
}

void RmArm::Get_Controller_Version()
{
    rm_robot_info_t robot_info;
    int32_t res;
    res = Rm_Api.rm_get_robot_info(robot_handle, &robot_info);
    if(res == 0)
    {
        controller_version = robot_info.robot_controller_version;
        RCLCPP_INFO (this->get_logger(),"controller version : %d",controller_version);
        
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Service_Get_Arm_Software_Version error = %d",res);
    }
}

// 机械臂固件版本信息查询，在Api中去掉了
// void RmArm::Arm_Get_Arm_Software_Version_Callback(const std_msgs::msg::Empty::SharedPtr msg)
// {
    //     char plan_version[50];
    //     char ctrl_version[50];
    //     char kernal1[50];
    //     char kernal2[50];
    //     char product_version[50];
//     int32_t res;
//     rm_ros_interfaces::msg::Armsoftversion Armsoftversion_msg;
//     copy = msg;
//     res = Rm_Api.Service_Get_Arm_Software_Version(m_sockhand, plan_version, ctrl_version, kernal1, kernal2, product_version);
//     if(res == 0)
//     {
//         Armsoftversion_msg.planversion = plan_version;
//         Armsoftversion_msg.ctrlversion = ctrl_version;
//         Armsoftversion_msg.kernal1 = kernal1;
//         Armsoftversion_msg.kernal2 = kernal2;
//         Armsoftversion_msg.productversion = product_version;
//         this->Get_Arm_Software_Version_Result->publish(Armsoftversion_msg);
//     }
//     else
//     {
    //         RCLCPP_INFO (this->get_logger(),"The error code is %d\n",res);
//     }

// }

// 20250425:在适配四代控制器时又选择保留
void RmArm::Arm_Get_Arm_Software_Info_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    rm_arm_software_version_t arm_software_info;
    memset(&arm_software_info, 0, sizeof(arm_software_info));
    int32_t res;
    copy = msg;
    res = Rm_Api.rm_get_arm_software_info(robot_handle, &arm_software_info);
    // res = Rm_Api.Service_Get_Arm_Software_Version(m_sockhand, plan_version, ctrl_version, kernal1, kernal2, product_version);
    if(res == 0)
    {
        if(controller_version==3){
            rm_ros_interfaces::msg::Armsoftversion Armsoftversion_msg;
            Armsoftversion_msg.plan_info.version = arm_software_info.plan_info.version;
            Armsoftversion_msg.plan_info.build_time = arm_software_info.plan_info.build_time;
            Armsoftversion_msg.ctrl_info.build_time = arm_software_info.ctrl_info.build_time;
            Armsoftversion_msg.ctrl_info.version = arm_software_info.ctrl_info.version;
            Armsoftversion_msg.product_version = arm_software_info.product_version;
            Armsoftversion_msg.controller_version = arm_software_info.robot_controller_version;
            Armsoftversion_msg.algorithm_info = arm_software_info.algorithm_info.version;
            Armsoftversion_msg.dynamic_info = arm_software_info.dynamic_info.model_version;
            Armsoftversion_msg.state = true;
            this->Get_Arm_Software_Version_Result->publish(Armsoftversion_msg);
        }
        if(controller_version==4){
            rm_ros_interfaces::msg::Armsoftversion Armsoftversion_msg;
            Armsoftversion_msg.algorithm_info = arm_software_info.algorithm_info.version;
            Armsoftversion_msg.ctrl_info.build_time = arm_software_info.ctrl_info.build_time;
            Armsoftversion_msg.ctrl_info.version = arm_software_info.ctrl_info.version;
            Armsoftversion_msg.product_version = arm_software_info.product_version;
            Armsoftversion_msg.controller_version = arm_software_info.robot_controller_version;
            Armsoftversion_msg.com_info.build_time = arm_software_info.com_info.build_time;
            Armsoftversion_msg.com_info.version = arm_software_info.com_info.version;
            Armsoftversion_msg.program_info.build_time = arm_software_info.program_info.build_time;
            Armsoftversion_msg.program_info.version = arm_software_info.program_info.version;
            Armsoftversion_msg.state = true;
            this->Get_Arm_Software_Version_Result->publish(Armsoftversion_msg);
        }
    }
    else
    {
        rm_ros_interfaces::msg::Armsoftversion Armsoftversion_msg;
        Armsoftversion_msg.state = false;
        this->Get_Arm_Software_Version_Result->publish(Armsoftversion_msg);
        RCLCPP_INFO (this->get_logger(),"The get_arm_software error code is %d\n",res);
    }

}

void RmArm::Arm_Get_Robot_Info_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    rm_robot_info_t arm_robot_info;
    memset(&arm_robot_info, 0, sizeof(arm_robot_info));
    int32_t res;
    rm_ros_interfaces::msg::RobotInfo robotinfo_msg;
    copy = msg;
    res = Rm_Api.rm_get_robot_info(robot_handle, &arm_robot_info);
    if(res == 0)
    {
        robotinfo_msg.arm_dof = arm_robot_info.arm_dof;
        robotinfo_msg.arm_model = arm_robot_info.arm_model;
        robotinfo_msg.force_type = arm_robot_info.force_type;
        robotinfo_msg.robot_controller_version = arm_robot_info.robot_controller_version;
        robotinfo_msg.state = true;
        this->Get_Robot_Info_Result->publish(robotinfo_msg);
    }
    else
    {
        robotinfo_msg.state = false;
        this->Get_Robot_Info_Result->publish(robotinfo_msg);
        RCLCPP_INFO (this->get_logger(),"The robot info error code is %d\n",res);
    }
}

void RmArm::Arm_Get_Joint_Software_Version_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    int joint_software_info[7];
    rm_ros_interfaces::msg::Jointversion jointsoftwareinfo;
    if(arm_dof_g == 6)
    jointsoftwareinfo.joint_version.resize(6);
    else
    jointsoftwareinfo.joint_version.resize(7);
    rm_version_t joint_version[7] = {0};
    copy = msg;
    res = Rm_Api.rm_get_joint_software_version(robot_handle, joint_software_info,joint_version);
    if(res == 0)
    {
        if(controller_version==3){
            for(int i=0;i<6;i++){
                jointsoftwareinfo.joint_version[i] = std::to_string(joint_software_info[i]);  //这里需要先转换成十六进制再转换成字符串
            }
            if(arm_dof_g == 7)
            {
                jointsoftwareinfo.joint_version[6] = std::to_string(joint_software_info[6]);
            }
        }
        if(controller_version==4){
            for(int i=0;i<6;i++){
                jointsoftwareinfo.joint_version[i] = joint_version[i].version;
            }
            if(arm_dof_g == 7)
            {
                jointsoftwareinfo.joint_version[6] = std::to_string(joint_software_info[6]);
            }
        }
        jointsoftwareinfo.state = true;
        this->Get_Joint_Software_Version_Result->publish(jointsoftwareinfo);
    }
    else
    {
        jointsoftwareinfo.state = true;
        this->Get_Joint_Software_Version_Result->publish(jointsoftwareinfo);
        RCLCPP_INFO (this->get_logger(),"The joint software info error code is %d\n",res);
    }
}
void RmArm::Arm_Get_Tool_Software_Version_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    rm_version_t end_v;
    int tool_software_info;
    // std_msgs::msg::String toolsoftwareinfo;
    rm_ros_interfaces::msg::Toolsoftwareversionv4 toolsoftwareinfo;
    copy = msg;
    res = Rm_Api.rm_get_tool_software_version(robot_handle, &tool_software_info,&end_v);
    if(res == 0)
    {
        if(controller_version==3){
            toolsoftwareinfo.tool_version = std::to_string(tool_software_info);
        }
        if(controller_version==4){
            toolsoftwareinfo.tool_version = end_v.version;
        }
        toolsoftwareinfo.state = true;
        this->Get_Tool_Software_Version_Result->publish(toolsoftwareinfo);
    }
    else
    {
        toolsoftwareinfo.state = false;
        this->Get_Tool_Software_Version_Result->publish(toolsoftwareinfo);
        RCLCPP_INFO (this->get_logger(),"The tool software error code is %d\n",res);
    }
}
void RmArm::Get_Trajectory_File_List_Callback(const rm_ros_interfaces::msg::Gettrajectorylist::SharedPtr msg)   //查询轨迹列表
{
    int32_t res;
    rm_trajectory_list_t trajectory_file_list;
    rm_ros_interfaces::msg::Trajectorylist get_trajectory_file_list;

    rm_ros_interfaces::msg::Trajectoryinfo tral_info;
    // copy = msg;
    int page_num,page_size;
    const char *vague_search=msg->vague_search.c_str();
    page_num = msg->page_num;
    page_size = msg->page_size;
    res = Rm_Api.rm_get_trajectory_file_list(robot_handle, page_num,page_size,vague_search,&trajectory_file_list);
    if(res == 0)
    {
        get_trajectory_file_list.page_num = trajectory_file_list.page_num;
        get_trajectory_file_list.page_size = trajectory_file_list.page_size;
        get_trajectory_file_list.total_size = trajectory_file_list.total_size;
        get_trajectory_file_list.vague_search = trajectory_file_list.vague_search;
        for(int i=0;i<trajectory_file_list.list_len;i++){
            tral_info.name = trajectory_file_list.tra_list[i].name;
            tral_info.create_time = trajectory_file_list.tra_list[i].create_time;
            tral_info.point_num = trajectory_file_list.tra_list[i].point_num;
            get_trajectory_file_list.tra_list.push_back(tral_info);
        }
        get_trajectory_file_list.state = true;
        this->Get_Trajectory_File_List_Result->publish(get_trajectory_file_list);
    }
    else
    {
        get_trajectory_file_list.state = false;
        this->Get_Trajectory_File_List_Result->publish(get_trajectory_file_list);
        RCLCPP_INFO (this->get_logger(),"The get_trajectory_file error code is %d\n",res);
    }
}
void RmArm::Set_Run_Trajectory_Callback(const std_msgs::msg::String::SharedPtr msg)   //开始运行指定轨迹
{
    int32_t res;
    std_msgs::msg::Bool set_run_trajectory_result;
    const char *trajectory_name=msg->data.c_str();
    res = Rm_Api.rm_set_run_trajectory(robot_handle, trajectory_name);
    if(res == 0)
    {
        set_run_trajectory_result.data = true;
        this->Set_Run_Trajectory_Result->publish(set_run_trajectory_result);
    }
    else
    {
        set_run_trajectory_result.data = false;
        this->Set_Run_Trajectory_Result->publish(set_run_trajectory_result);
        RCLCPP_INFO (this->get_logger(),"Set_Run_Trajectory error code is %d\n",res);
    }
}
void RmArm::Delete_Trajectory_File_Callback(const std_msgs::msg::String::SharedPtr msg)   //删除指定轨迹
{
    int32_t res;
    std_msgs::msg::Bool Delete_Trajectory_File_result;
    const char *trajectory_name=msg->data.c_str();
    res = Rm_Api.rm_delete_trajectory_file(robot_handle, trajectory_name);
    if(res == 0)
    {
        Delete_Trajectory_File_result.data = true;
        this->Delete_Trajectory_File_Result->publish(Delete_Trajectory_File_result);
    }
    else
    {
        Delete_Trajectory_File_result.data = false;
        this->Delete_Trajectory_File_Result->publish(Delete_Trajectory_File_result);
        RCLCPP_INFO (this->get_logger(),"Set_Run_Trajectory error code is %d\n",res);
    }
}
void RmArm::Save_Trajectory_File_Callback(const std_msgs::msg::String::SharedPtr msg)   //保存轨迹到控制机器
{
    int32_t res;
    std_msgs::msg::Bool Save_Trajectory_File_result;
    const char *trajectory_name=msg->data.c_str();
    res = Rm_Api.rm_save_trajectory_file(robot_handle, trajectory_name);
    if(res == 0)
    {
        Save_Trajectory_File_result.data = true;
        this->Save_Trajectory_File_Result->publish(Save_Trajectory_File_result);
    }
    else
    {
        Save_Trajectory_File_result.data = false;
        this->Save_Trajectory_File_Result->publish(Save_Trajectory_File_result);
        RCLCPP_INFO (this->get_logger(),"Save_Trajectory_File error code is %d\n",res);
    }
}

void RmArm::Arm_Get_Flowchart_Program_Run_State_Callback(const std_msgs::msg::Empty::SharedPtr msg)// 不支持三代控制器
{
    int32_t res;
    rm_ros_interfaces::msg::Flowchartrunstate flowchatrunstate;
    rm_flowchart_run_state_t flow_run_state;
    copy = msg;
    res = Rm_Api.rm_get_flowchart_program_run_state(robot_handle, &flow_run_state);
    if(res == 0)
    {
        flowchatrunstate.run_state = flow_run_state.run_state;
        flowchatrunstate.id = flow_run_state.id;
        flowchatrunstate.name = flow_run_state.name;
        flowchatrunstate.plan_speed = flow_run_state.plan_speed;
        flowchatrunstate.step_mode = flow_run_state.step_mode;
        flowchatrunstate.modal_id = flow_run_state.modal_id;
        flowchatrunstate.state = true;
        this->Get_Flowchart_Program_Run_State_Result->publish(flowchatrunstate);
    }
    else
    {
        flowchatrunstate.state = false;
        this->Get_Flowchart_Program_Run_State_Result->publish(flowchatrunstate);
        RCLCPP_INFO (this->get_logger(),"The flow chat run error code is %d\n",res);
    }
}


// ------------------------------------------Modbus相关------------------------------------------
void RmArm::Add_Modbus_Tcp_Master_Callback(const rm_ros_interfaces::msg::Modbustcpmasterinfo::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_tcp_master_info_t master;
    std_msgs::msg::Bool Add_Modbus_Tcp_Master;
    strcpy(master.master_name, msg->master_name.c_str());
    strcpy(master.ip, msg->ip.c_str());
    master.port = msg->port;
    if(controller_type == 4)
    {
        res = Rm_Api.rm_add_modbus_tcp_master(robot_handle, master);
        if(res == 0)
        {   
            Add_Modbus_Tcp_Master.data = true;
            this->Add_Modbus_Tcp_Master_Result->publish(Add_Modbus_Tcp_Master);
        }
        else
        {
            Add_Modbus_Tcp_Master.data = false;
            this->Add_Modbus_Tcp_Master_Result->publish(Add_Modbus_Tcp_Master);
            RCLCPP_INFO (this->get_logger(),"The Add_Modbus_Tcp error code is %d\n",res);
        }
    }
    else
    {
        Add_Modbus_Tcp_Master.data = false;
        this->Add_Modbus_Tcp_Master_Result->publish(Add_Modbus_Tcp_Master);
        RCLCPP_INFO (this->get_logger(),"Add_Modbus_Tcp should in controller version 4 this is 3 \n");
    }
    
    
}

void RmArm::Update_Modbus_Tcp_Master_Callback(const rm_ros_interfaces::msg::Modbustcpmasterupdata::SharedPtr msg)
{
    int32_t res;
    rm_modbus_tcp_master_info_t master;
    // copy = msg;
    std_msgs::msg::Bool Update_Modbus_Tcp_Master_result;
    char *old_master_name =  (char*)malloc(14*sizeof(char));
    strcpy(old_master_name, msg->master_name.c_str());
    strcpy(master.master_name, msg->new_master_name.c_str());
    strcpy(master.ip, msg->ip.c_str());
    master.port = msg->port;
    
    res = Rm_Api.rm_update_modbus_tcp_master(robot_handle, old_master_name,master);
        
    if(res == 0)
    {
        Update_Modbus_Tcp_Master_result.data = true;
        this->Update_Modbus_Tcp_Master_Result->publish(Update_Modbus_Tcp_Master_result);
    }
    else
    {
        Update_Modbus_Tcp_Master_result.data = false;
        this->Update_Modbus_Tcp_Master_Result->publish(Update_Modbus_Tcp_Master_result);
        RCLCPP_INFO (this->get_logger(),"The error code is %d\n",res);
    }
}

void RmArm::Delete_Modbus_Tcp_Master_Callback(const rm_ros_interfaces::msg::Mastername::SharedPtr msg)
{
    int32_t res;
    char master_name[20];
    std_msgs::msg::Bool Delete_Modbus_Tcp_Master_result;
    strcpy(master_name, msg->master_name.c_str());
    
    if(controller_type == 4)
    {
        res = Rm_Api.rm_delete_modbus_tcp_master(robot_handle, master_name);
    }
    else
    {
        res = Rm_Api.rm_close_modbustcp_mode(robot_handle);
    }
        
    if(res == 0)
    {
        Delete_Modbus_Tcp_Master_result.data = true;
        this->Delete_Modbus_Tcp_Master_Result->publish(Delete_Modbus_Tcp_Master_result);
    }
    else
    {
        Delete_Modbus_Tcp_Master_result.data = false;
        this->Delete_Modbus_Tcp_Master_Result->publish(Delete_Modbus_Tcp_Master_result);
        RCLCPP_INFO (this->get_logger(),"The Delete_Modbus_Tcp_Master error code is %d\n",res);
    }
}

void RmArm::Get_Modbus_Tcp_Master_Callback(const rm_ros_interfaces::msg::Mastername::SharedPtr msg)
{
    int32_t res;
    rm_modbus_tcp_master_info_t master;
    rm_ros_interfaces::msg::Modbustcpmasterinfo get_Tcp_Master_info;
    // copy = msg;
    char master_name[20];
    strcpy(master_name, msg->master_name.c_str());
    
    res = Rm_Api.rm_get_modbus_tcp_master(robot_handle, master_name,&master);
    

    if(res == 0)
    {
        get_Tcp_Master_info.ip = master.ip;
        get_Tcp_Master_info.master_name = master.master_name;
        get_Tcp_Master_info.port = master.port;
        get_Tcp_Master_info.state = true;
        this->Get_Modbus_Tcp_Master_Result->publish(get_Tcp_Master_info);
    }
    else
    {
        get_Tcp_Master_info.state = false;
        this->Get_Modbus_Tcp_Master_Result->publish(get_Tcp_Master_info);
        RCLCPP_INFO (this->get_logger(),"The get_Tcp_Master error code is %d\n",res);
    }
}

void RmArm::Get_Modbus_Tcp_Master_List_Callback(const rm_ros_interfaces::msg::Getmodbustcpmasterlist::SharedPtr msg)
{
    int32_t res;
    rm_modbus_tcp_master_list_t master_list;
    rm_ros_interfaces::msg::Modbustcpmasterlist get_Tcp_Master_list;
    rm_ros_interfaces::msg::Modbustcpmasterinfo master_info;
    // copy = msg;
    int page_num,page_size;
    char vague_search[20];
    page_num = msg->page_num;
    page_size = msg->page_size;
    strcpy(vague_search, msg->vague_search.c_str());
    
    res = Rm_Api.rm_get_modbus_tcp_master_list(robot_handle, page_num,page_size,vague_search,&master_list);
        
    if(res == 0)
    {
        get_Tcp_Master_list.page_num = master_list.page_num;
        get_Tcp_Master_list.page_size = master_list.page_size;
        get_Tcp_Master_list.total_size = master_list.total_size;
        get_Tcp_Master_list.vague_search = master_list.vague_search;
        for(int i=0;i<master_list.list_len;i++){
            master_info.ip = master_list.master_list[i].ip;
            master_info.master_name = master_list.master_list[i].master_name;
            master_info.port = master_list.master_list[i].port;
            get_Tcp_Master_list.master_list.push_back(master_info);
        }
        get_Tcp_Master_list.state = true;
        this->Get_Modbus_Tcp_Master_List_Result->publish(get_Tcp_Master_list);
    }
    else
    {
        get_Tcp_Master_list.state = false;
        this->Get_Modbus_Tcp_Master_List_Result->publish(get_Tcp_Master_list);
        RCLCPP_INFO (this->get_logger(),"The get_Tcp_Master_list error code is %d\n",res);
    }
}

void RmArm::Set_Controller_RS485_Mode_Callback(const rm_ros_interfaces::msg::RS485params::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    int tool_rs485_mode,baudrate;
    std_msgs::msg::Bool controller_RS485_mode_set_result;
    tool_rs485_mode = msg->mode;
    baudrate = msg->baudrate;
    // RCLCPP_INFO (this->get_logger(),"mode is %d baudrate is %d\n",tool_rs485_mode,baudrate);
    if(controller_type == 4)
    res = Rm_Api.rm_set_controller_rs485_mode(robot_handle, tool_rs485_mode, baudrate);
    else
    {
        res = Rm_Api.rm_set_modbus_mode(robot_handle, tool_rs485_mode, baudrate, TIME_OUT);
    }
    if(res == 0)
    {
        controller_RS485_mode_set_result.data = true;
        this->Set_Controller_RS485_Mode_Result->publish(controller_RS485_mode_set_result);
    }
    else
    {
        controller_RS485_mode_set_result.data = false;
        this->Set_Controller_RS485_Mode_Result->publish(controller_RS485_mode_set_result);
        RCLCPP_ERROR (this->get_logger(),"The set_controller_rs485 error code is %d\n",res);
    }
}
void RmArm::Set_Controller_Tcp_Mode_Callback(const rm_ros_interfaces::msg::Modbustcpmasterinfo::SharedPtr msg)
{
    int32_t res;
    std_msgs::msg::Bool controller_Tcp_mode_set_result;
    
    if(controller_type == 3)
    {
        std::string ip_str;
        int port;
        ip_str = msg->ip;
        const char *ip = ip_str.c_str();
        port = msg->port;
        res = Rm_Api.rm_set_modbustcp_mode(robot_handle, ip, port, 2000);
        if(res == 0)
        {
            controller_Tcp_mode_set_result.data = true;
            this->Set_Controller_Tcp_Modbus_Result->publish(controller_Tcp_mode_set_result);
        }
        else
        {
            controller_Tcp_mode_set_result.data = false;
            this->Set_Controller_Tcp_Modbus_Result->publish(controller_Tcp_mode_set_result);
            RCLCPP_INFO (this->get_logger(),"The set_controller_tcp error code is %d\n",res);
        }
    }
    else
    {
        controller_Tcp_mode_set_result.data = false;
        this->Set_Controller_Tcp_Modbus_Result->publish(controller_Tcp_mode_set_result);
        RCLCPP_INFO (this->get_logger(),"The controller type is error should be 3");
        return ;
    }
}
void RmArm::Close_Controller_RS485_Modbus_Callback(const std_msgs::msg::UInt16::SharedPtr msg)
{
    int32_t res;
    std_msgs::msg::Bool close_RS485_modbus_result;
    int port = msg->data;
    if(controller_type == 3)
    {
        res = Rm_Api.rm_close_modbus_mode(robot_handle, port);
        if(res == 0)
        {
            close_RS485_modbus_result.data = true;
            this->Close_Controller_RS485_Modbus_Result->publish(close_RS485_modbus_result);
        }
        else
        {
            close_RS485_modbus_result.data = false;
            this->Close_Controller_RS485_Modbus_Result->publish(close_RS485_modbus_result);
            RCLCPP_INFO (this->get_logger(),"The close_controller_rs485 error code is %d\n",res);
        }
    }
    else
    {
        close_RS485_modbus_result.data = false;
        this->Close_Controller_RS485_Modbus_Result->publish(close_RS485_modbus_result);
        RCLCPP_INFO (this->get_logger(),"The controller_version is error should be 3\n");
    }
    
}
void RmArm::Close_Controller_Tcp_Modbus_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    copy = msg;
    std_msgs::msg::Bool close_tcp_modbus_result;
    if(controller_type == 3)
    {
        res = Rm_Api.rm_close_modbustcp_mode(robot_handle);
        RCLCPP_INFO (this->get_logger(),"The close_controller_tcp error code is %d\n",res);
        if(res == 0)
        {
            close_tcp_modbus_result.data = true;
            this->Close_Controller_Tcp_Modbus_Result->publish(close_tcp_modbus_result);
        }
        else
        {
            close_tcp_modbus_result.data = false;
            this->Close_Controller_Tcp_Modbus_Result->publish(close_tcp_modbus_result);
            RCLCPP_INFO (this->get_logger(),"The close_controller_tcp error code is %d\n",res);
        }
    }
    else
    {
        close_tcp_modbus_result.data = false;
        this->Close_Controller_Tcp_Modbus_Result->publish(close_tcp_modbus_result);
        RCLCPP_INFO (this->get_logger(),"The controller_version is error should be 3\n");
    }
    
}
void RmArm::Get_Controller_RS485_Mode_v4_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    int tool_rs485_mode, baudrate;
    rm_ros_interfaces::msg::RS485params controller_rs485_mode_get_result;
    copy = msg;
    
    res = Rm_Api.rm_get_controller_rs485_mode_v4(robot_handle, &tool_rs485_mode, &baudrate);
    
    if(res == 0)
    {
        controller_rs485_mode_get_result.mode = tool_rs485_mode;
        controller_rs485_mode_get_result.baudrate = baudrate;
        controller_rs485_mode_get_result.state = true;
        this->Get_Controller_RS485_Mode_v4_Result->publish(controller_rs485_mode_get_result);
    }
    else
    {
        controller_rs485_mode_get_result.state = false;
        this->Get_Controller_RS485_Mode_v4_Result->publish(controller_rs485_mode_get_result);
        RCLCPP_INFO (this->get_logger(),"The get_controller_rs485_mode_v4 error code is %d\n",res);
    }
}
void RmArm::Set_Tool_RS485_Mode_Callback(const rm_ros_interfaces::msg::RS485params::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    int tool_rs485_mode,baudrate;
    std_msgs::msg::Bool tool_RS485_mode_set_result;
    tool_rs485_mode = msg->mode;
    baudrate = msg->baudrate;
    
    res = Rm_Api.rm_set_tool_rs485_mode(robot_handle, tool_rs485_mode, baudrate);
    
    if(res == 0)
    {
        tool_RS485_mode_set_result.data = true;
        this->Set_Tool_RS485_Mode_Result->publish(tool_RS485_mode_set_result);
    }
    else
    {
        tool_RS485_mode_set_result.data = false;
        this->Set_Tool_RS485_Mode_Result->publish(tool_RS485_mode_set_result);
        RCLCPP_INFO (this->get_logger(),"The set_tool_rs485_mode error code is %d\n",res);
    }
}
void RmArm::Get_Tool_RS485_Mode_v4_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    int tool_rs485_mode = 0;
    int baudrate = 0;
    rm_ros_interfaces::msg::RS485params tool_rs485_mode_get_result;
    copy = msg;
    res = Rm_Api.rm_get_tool_rs485_mode_v4(robot_handle, &tool_rs485_mode, &baudrate);
    
    if(res == 0)
    {
        tool_rs485_mode_get_result.mode = tool_rs485_mode;
        tool_rs485_mode_get_result.baudrate = baudrate;
        tool_rs485_mode_get_result.state = true;
        this->Get_Tool_RS485_Mode_v4_Result->publish(tool_rs485_mode_get_result);
    }
    else
    {
        tool_rs485_mode_get_result.state = false;
        this->Get_Tool_RS485_Mode_v4_Result->publish(tool_rs485_mode_get_result);
        RCLCPP_INFO (this->get_logger(),"The get_tool_rs485_mode_v4 error code is %d\n",res);
    }
}

void RmArm::Read_Modbus_RTU_Coils_Callback(const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_rtu_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata read_coil_data;
    rm_peripheral_read_write_params_t params_coils;
    param.address = msg->address;
    param.device = msg->device;
    param.type = msg->type;
    param.num = msg->num;

    int data[150] = {0}; // 要读的数据的数量，数据长度不超过100
    int data_coil;
    
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_coils num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_rtu_coils(robot_handle, param, data);
    }
    else
    {
        params_coils.port = param.type;
        params_coils.address = param.address;
        params_coils.num  = param.num;
        params_coils.device = param.device;
        if(params_coils.num<=0)
        {
            param.num = params_coils.num = 1;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_coils num must more than 0\n");
        }
        else if(params_coils.num>120)
        {
            param.num = params_coils.num = 120;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_coils num is over 120 use 120\n");
        }
        if(params_coils.num<=8&&params_coils.num>0)
        {
            res = Rm_Api.rm_read_coils(robot_handle, params_coils, &data_coil);
        }
        else if(params_coils.num>8&&params_coils.num<=120)
        {
            res = Rm_Api.rm_read_multiple_coils(robot_handle, params_coils, data);
        }
        
    }
    if(res == 0)
    {
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                read_coil_data.read_data.push_back(data[i]);
            }
            read_coil_data.state = true;
            this->Read_Modbus_RTU_Coils_Result->publish(read_coil_data);
        }
        else
        {
            if((int)((params_coils.num+7)/8)<=1)
            {
                read_coil_data.read_data.push_back(data_coil);
            }
            else
            {
                for(int i=0;i<(params_coils.num+7)/8;i++)
                {
                    // RCLCPP_INFO (this->get_logger(),"data is %d",data[i]);
                    read_coil_data.read_data.push_back(data[i]);
                }
            }
            read_coil_data.state = true;
            this->Read_Modbus_RTU_Coils_Result->publish(read_coil_data);
        }
    }
    else
    {
        read_coil_data.state = false;
        this->Read_Modbus_RTU_Coils_Result->publish(read_coil_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_rtu_coils error code is %d\n",res);
    }
}
void RmArm::Write_Modbus_RTU_Coils_Callback(const rm_ros_interfaces::msg::Modbusrtuwriteparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_rtu_write_params_t param;
    std_msgs::msg::Bool write_coil_data_result;
    param.address = msg->address;
    param.device = msg->device;
    param.type = msg->type;
    param.num = msg->num;
    if(controller_type == 4)
    {
        if((param.num == int(msg->data.size()))&&(param.num<=100))
        {
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
        }
        else if(msg->data.size()<=100)
        {
            param.num = msg->data.size();
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_rtu_coils num is diff with data size use data size %d\n",param.num);
        }
        else if(msg->data.size()>100)
        {
            param.num = 100;
            for(int i=0;i<100;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_rtu_coils num is over 100 use 100\n");
        }
        
        res = Rm_Api.rm_write_modbus_rtu_coils(robot_handle, param);
    }
    else if(controller_type == 3)
    {
        rm_peripheral_read_write_params_t params_coils;
        params_coils.port = param.type;
        params_coils.address = param.address;
        params_coils.device = param.device;
        if(param.num <= 1)
        {
            // params_coils.num = param.num;
            int data = msg->data[0];
            res = rm_write_single_coil(robot_handle,params_coils, data);
        }
        else
        {
            if(((int)msg->data.size() == (param.num)/8))
            {
                if(param.num<=160)
                params_coils.num = param.num;
                else if((param.num>160))
                {
                    params_coils.num = 160;
                }
            }
            else if((int)(msg->data.size()*8) > param.num)
            {
                if(param.num<160)
                {
                    params_coils.num = param.num;
                }
            }
            else
            {
                write_coil_data_result.data = false;
                this->Write_Modbus_RTU_Coils_Result->publish(write_coil_data_result);
                RCLCPP_ERROR (this->get_logger(),"The write_modbus_rtu_coils not receive enough data !");
                return ;
            }
            int coil_data[25];
            for(int i=0;i<(int)msg->data.size();i++)
            {
                coil_data[i] = msg->data[i];
                // RCLCPP_ERROR (this->get_logger(),"num is %d data is %d",params_coils.num,coil_data[i]);
            }
            
            res = rm_write_coils(robot_handle,params_coils, coil_data);
        }
    }
    
    if(res == 0)
    {
        write_coil_data_result.data = true;
        this->Write_Modbus_RTU_Coils_Result->publish(write_coil_data_result);
    }
    else
    {
        write_coil_data_result.data = false;
        this->Write_Modbus_RTU_Coils_Result->publish(write_coil_data_result);
        RCLCPP_INFO (this->get_logger(),"The write_modbus_rtu_coils error code is %d\n",res);
    }
}


void RmArm::Read_Modbus_RTU_Input_Status_Callback(const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_rtu_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata read_input_status_data;
    rm_peripheral_read_write_params_t params_coils;
    int data_coil;
    param.address = msg->address;
    param.device = msg->device;
    param.type = msg->type;
    param.num = msg->num;
    int data[150]; // 要读的数据的数量，数据长度不超过100
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_input_status num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_rtu_input_status(robot_handle, param, data);
    }
    else
    {
        params_coils.port = param.type;
        params_coils.address = param.address;
        params_coils.num  = param.num;
        params_coils.device = param.device;
        if(params_coils.num<=8&&params_coils.num>0)
        {
            res = Rm_Api.rm_read_input_status(robot_handle, params_coils, &data_coil);
            // RCLCPP_INFO (this->get_logger(),"data is %d,controller_type is %d\n",data_coil,controller_type);
        }
        else
        {
            RCLCPP_ERROR (this->get_logger(),"The read_modbus_rtu_input_status num is error\n");
            read_input_status_data.state = false;
            this->Read_Modbus_RTU_Input_Status_Result->publish(read_input_status_data);
            return ;
        }
    }
    if(res == 0)
    {
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                read_input_status_data.read_data.push_back(data[i]);
            }
            read_input_status_data.state = true;
            this->Read_Modbus_RTU_Input_Status_Result->publish(read_input_status_data);
        }
        else
        {
            read_input_status_data.read_data.push_back(data_coil);
            read_input_status_data.state = true;
            this->Read_Modbus_RTU_Input_Status_Result->publish(read_input_status_data);
        }
    }
    else
    {
        read_input_status_data.state = false;
        this->Read_Modbus_RTU_Input_Status_Result->publish(read_input_status_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_rtu_input error code is %d\n",res);
    }
}

void RmArm::Read_Modbus_RTU_Holding_Registers_Callback(const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_rtu_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata read_holding_registers_data;
    param.address = msg->address;
    param.device = msg->device;
    param.type = msg->type;
    param.num = msg->num;
    int hold_data;

    int data[100]; // 要读的数据的数量，数据长度不超过100
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_holding_registers num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_rtu_holding_registers(robot_handle, param, data);
    }
    else if(controller_type == 3)
    {
        rm_peripheral_read_write_params_t params_coils;
        params_coils.port = msg->type;
        params_coils.address = msg->address;
        params_coils.device = msg->device;
        if(param.num<=1)
        {
            res = Rm_Api.rm_read_holding_registers(robot_handle, params_coils, &hold_data);
        }
        else
        {
            if(param.num>12)
            {
                param.num = 12;
                RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_holding_registers num is over 12 use 12\n");
            }
            params_coils.num = param.num;
            res = Rm_Api.rm_read_multiple_holding_registers(robot_handle, params_coils, data);
        }
    }
    if(res == 0)
    {
        read_holding_registers_data.state = true;
        if(controller_type == 4)
        {    for(int i=0;i<param.num;i++){
                read_holding_registers_data.read_data.push_back(data[i]);
            }    
        }
        else
        {
            if(param.num<=1)
            {
                read_holding_registers_data.read_data.push_back(hold_data);
            }
            else
            {
                for(int i=0;i<param.num*2;i++)
                {
                    read_holding_registers_data.read_data.push_back(data[i]);
                }
            }
        }
        this->Read_Modbus_RTU_Holding_Registers_Result->publish(read_holding_registers_data);
    }
    else
    {
        read_holding_registers_data.state = false;
        this->Read_Modbus_RTU_Holding_Registers_Result->publish(read_holding_registers_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_rtu_holding error code is %d\n",res);
    }
}

void RmArm::Write_Modbus_RTU_Registers_Callback(const rm_ros_interfaces::msg::Modbusrtuwriteparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_rtu_write_params_t param;
    std_msgs::msg::Bool write_Registers_data_result;
    param.address = msg->address;
    param.device = msg->device;
    param.type = msg->type;
    param.num = msg->num;
    // for(int i=0;i<param.num;i++){
    //     param.data[i] = msg->data[i];
    // }
    if(controller_type == 4)
    {
        if((param.num == int(msg->data.size()))&&(param.num<=100))
        {
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
        }
        else if(msg->data.size()<=100)
        {
            param.num = msg->data.size();
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_rtu_registers num is diff with data size use data size %d\n",param.num);
        }
        else if(msg->data.size()>100)
        {
            param.num = 100;
            for(int i=0;i<100;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_rtu_registers num is over 100 use 100\n");
        }
        
        res = Rm_Api.rm_write_modbus_rtu_registers(robot_handle, param);
    }
    else
    {
        rm_peripheral_read_write_params_t params_coils;
        params_coils.port = msg->type;
        params_coils.address = msg->address;
        params_coils.device = msg->device;
        int hold_data;
        if(param.num<=1)
        {
            hold_data = msg->data[0];
            res = rm_write_single_register(robot_handle,params_coils, hold_data);
        }
        else
        {
            if((int)msg->data.size() == param.num*2)
            {
                if(param.num<=10)
                params_coils.num = param.num;
                else if((param.num>10))
                {
                    params_coils.num = 10;
                    RCLCPP_WARN (this->get_logger(),"The write_modbus_rtu_registers num is over 10 use 10\n");
                }
            }
            else 
            {
                if(msg->data.size()<20)
                {
                    params_coils.num = (msg->data.size()/2);
                }
                else
                {
                    params_coils.num = 10;
                    RCLCPP_WARN (this->get_logger(),"The write_modbus_rtu_registers num is over 10 use 10\n");
                }
            }
            int hold_mul_data[10];
            for(int i=0;i<(params_coils.num*2);i++)
            {
                hold_mul_data[i] = msg->data[i];
            }
            res = rm_write_registers(robot_handle,params_coils, hold_mul_data);
        }
    }
    
    if(res == 0)
    {
        write_Registers_data_result.data = true;
        this->Write_Modbus_RTU_Registers_Result->publish(write_Registers_data_result);
    }
    else
    {
        write_Registers_data_result.data = false;
        this->Write_Modbus_RTU_Registers_Result->publish(write_Registers_data_result);
        RCLCPP_INFO (this->get_logger(),"The write_modbus_rtu_registers error code is %d\n",res);
    }
}

void RmArm::Read_Modbus_RTU_Input_Registers_Callback(const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_rtu_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata read_input_registers_data;
    param.address = msg->address;
    param.device = msg->device;
    param.type = msg->type;
    param.num = msg->num;

    int data[100]; // 要读的数据的数量，数据长度不超过100
    int input_data;
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_input_registers num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_rtu_input_registers(robot_handle, param, data);
    }
    else if(controller_type == 3)
    {
        rm_peripheral_read_write_params_t params_coils;
        
        params_coils.port = msg->type;
        params_coils.address = msg->address;
        params_coils.device = msg->device;
        if(param.num<=1)
        {
            res = Rm_Api.rm_read_input_registers(robot_handle, params_coils, &input_data);
        }
        else
        {
            if(param.num>12)
            {
                param.num = 12;
                RCLCPP_WARN (this->get_logger(),"The read_modbus_rtu_input_registers num is over 12 use 12\n");
            }
            params_coils.num = param.num;
            res = Rm_Api.rm_read_multiple_input_registers(robot_handle, params_coils, data);
            
        }
    }
    if(res == 0)
    {
        read_input_registers_data.state = true;
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                read_input_registers_data.read_data.push_back(data[i]);
            }
        }
        else
        {
            if(param.num<=1)
            {
                read_input_registers_data.read_data.push_back(input_data);
            }
            else
            {
                for(int i=0;i<param.num*2;i++)
                {
                    read_input_registers_data.read_data.push_back(data[i]);
                }
            }
        }
        this->Read_Modbus_RTU_Input_Registers_Result->publish(read_input_registers_data);
    }
    else
    {
        read_input_registers_data.state = false;
        this->Read_Modbus_RTU_Input_Registers_Result->publish(read_input_registers_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_rtu_input_registers error code is %d\n",res);
    }
}

void RmArm::Read_Modbus_TCP_Coils_Callback(const rm_ros_interfaces::msg::Modbustcpreadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_tcp_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata tcp_read_coil_data;
    rm_peripheral_read_write_params_t params_coils;
    param.address = msg->address;
    strcpy(param.master_name, msg->master_name.c_str());
    strcpy(param.ip, msg->ip.c_str());
    param.port = msg->port;
    param.num = msg->num;
    int data[120]; // 要读的数据的数量，数据长度不超过100
    int data_coil;
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_tcp_coils num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_tcp_coils(robot_handle, param, data);
    }
    else
    {
        
        params_coils.port = 3;
        params_coils.address = param.address;
        if(param.num>120)
        {
            param.num = 120;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_tcp_coils num is over 120 use 120\n");
        }
        params_coils.num  = param.num;
        // params_coils.device = param.device;
        if(params_coils.num<=8)
        {
            res = Rm_Api.rm_read_coils(robot_handle, params_coils, &data_coil);
        }
        else if(params_coils.num>8)
        {
            res = Rm_Api.rm_read_multiple_coils(robot_handle, params_coils, data);
        }
    }
    if(res == 0)
    {
        tcp_read_coil_data.state = true;
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                tcp_read_coil_data.read_data.push_back(data[i]);
            }
        }
        else
        {
            if((int)((params_coils.num+7)/8)<=1)
            {
                tcp_read_coil_data.read_data.push_back(data_coil);
            }
            else
            {
                for(int i=0;i<(params_coils.num+7)/8;i++)
                {
                    tcp_read_coil_data.read_data.push_back(data[i]);
                }
            }
            this->Read_Modbus_TCP_Coils_Result->publish(tcp_read_coil_data);
        }
    }
    else
    {
        tcp_read_coil_data.state = false;
        this->Read_Modbus_TCP_Coils_Result->publish(tcp_read_coil_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_tcp_coils error code is %d\n",res);
    }
}
void RmArm::Write_Modbus_TCP_Coils_Callback(const rm_ros_interfaces::msg::Modbustcpwriteparams::SharedPtr msg)
{
    int32_t res;
    rm_modbus_tcp_write_params_t param;
    std_msgs::msg::Bool tcp_write_coil_data_result;
    param.address = msg->address;
    strcpy(param.master_name, msg->master_name.c_str());
    strcpy(param.ip, msg->ip.c_str());
    param.port = msg->port;
    param.num = msg->num;
    // for(int i=0;i<param.num;i++){
    //     param.data[i] = msg->data[i];
    // }
    if(controller_type == 4)
    {
        if((param.num == int(msg->data.size()))&&(param.num<=100))
        {
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
        }
        else if(msg->data.size()<=100)
        {
            param.num = msg->data.size();
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_tcp_coils num is diff with data size use data size %d\n",param.num);
        }
        else if(msg->data.size()>100)
        {
            param.num = 100;
            for(int i=0;i<100;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_tcp_coils num is over 100 use 100\n");
        }
        
        res = Rm_Api.rm_write_modbus_tcp_coils(robot_handle, param);
    }
    else
    {
        rm_peripheral_read_write_params_t params_coils;
        params_coils.port = 3;
        params_coils.address = param.address;
        params_coils.num  = param.num;
        // params_coils.device = param.device;
        if(param.num <= 8)
        {
            int data = msg->data[0];
            res = rm_write_single_coil(robot_handle,params_coils, data);
        }
        else
        {
            if(((int)msg->data.size() == (param.num)/8))
            {
                if(param.num<=160)
                params_coils.num = param.num;
                else if((param.num>160))
                {
                    params_coils.num = 160;
                }
            }
            else if((int)(msg->data.size()*8) > param.num)
            {
                if(param.num<160)
                {
                    params_coils.num = param.num;
                }
                // else
                // {
                //     params_coils.num = 160;
                // }
            }
            else
            {
                tcp_write_coil_data_result.data = false;
                this->Write_Modbus_TCP_Coils_Result->publish(tcp_write_coil_data_result);
                RCLCPP_ERROR (this->get_logger(),"The write_modbus_tcp_coils not receive enough data !");
                return ;
            }
            int coil_data[160];
            for(int i=0;i<(int)msg->data.size();i++)
            {
                coil_data[i] = msg->data[i];
            }
            res = rm_write_coils(robot_handle,params_coils, coil_data);
        }
    }
    
    if(res == 0)
    {
        tcp_write_coil_data_result.data = true;
        this->Write_Modbus_TCP_Coils_Result->publish(tcp_write_coil_data_result);
    }
    else
    {
        tcp_write_coil_data_result.data = false;
        this->Write_Modbus_TCP_Coils_Result->publish(tcp_write_coil_data_result);
        RCLCPP_INFO (this->get_logger(),"The write_modbus_tcp_coils error code is %d\n",res);
    }
}


void RmArm::Read_Modbus_TCP_Input_Status_Callback(const rm_ros_interfaces::msg::Modbustcpreadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_tcp_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata tcp_read_input_status_data;
    rm_peripheral_read_write_params_t params_coils;
    param.address = msg->address;
    strcpy(param.master_name, msg->master_name.c_str());
    strcpy(param.ip, msg->ip.c_str());
    param.port = msg->port;
    param.num = msg->num;
    int data[150]; // 要读的数据的数量，数据长度不超过100
    int data_coil;
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_tcp_input_status num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_tcp_input_status(robot_handle, param, data);
    }
    else
    {
        params_coils.port = 3;
        params_coils.address = param.address;
        if(param.num>120)
        {
            param.num = 120;
        }
        else if(param.num<1)
        {
            param.num = 1;
        }
        params_coils.num  = param.num;
        // params_coils.device = param.device;
        if(params_coils.num<=8)
        {
            res = Rm_Api.rm_read_input_status(robot_handle, params_coils, &data_coil);
        }
        else if(params_coils.num>8)
        {
            // res = Rm_Api.rm_read_multiple_input_registers(robot_handle, params_coils, data);
            res = -10;
            RCLCPP_INFO (this->get_logger(),"The rm_read_input_status not support read more than 8 ");
        }
    }

    if(res == 0)
    {
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                tcp_read_input_status_data.read_data.push_back(data[i]);
            }
            tcp_read_input_status_data.state = true;
            this->Read_Modbus_TCP_Input_Status_Result->publish(tcp_read_input_status_data);
        }
        else
        {
            if((params_coils.num+7)/8>1)
            {
                for(int i=0;i<(params_coils.num+7)/8;i++)
                {
                    tcp_read_input_status_data.read_data.push_back(data[i]);
                }
            }
            else
            {
                tcp_read_input_status_data.read_data.push_back(data_coil);
            }
            tcp_read_input_status_data.state = true;
            this->Read_Modbus_TCP_Input_Status_Result->publish(tcp_read_input_status_data);
        }
    }
    else
    {
        tcp_read_input_status_data.state = false;
        this->Read_Modbus_TCP_Input_Status_Result->publish(tcp_read_input_status_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_tcp_input_status error code is %d\n",res);
    }
}

void RmArm::Read_Modbus_TCP_Holding_Registers_Callback(const rm_ros_interfaces::msg::Modbustcpreadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_tcp_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata tcp_read_holding_registers_data;
    param.address = msg->address;
    strcpy(param.master_name, msg->master_name.c_str());
    strcpy(param.ip, msg->ip.c_str());
    param.port = msg->port;
    param.num = msg->num;
    int data[100]; // 要读的数据的数量，数据长度不超过100
    int hold_data;
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_tcp_holding_registers num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_tcp_holding_registers(robot_handle, param, data);
    }
    else if(controller_type == 3)
    {
        rm_peripheral_read_write_params_t params_coils;
        params_coils.port = 3;
        params_coils.address = msg->address;
        // params_coils.device = msg->device;
        if(param.num<=1)
        {
            res = Rm_Api.rm_read_holding_registers(robot_handle, params_coils, &hold_data);
        }
        else
        {
            if(param.num>12)
            {
                param.num = 12;
            }
            params_coils.num = param.num;
            res = Rm_Api.rm_read_multiple_holding_registers(robot_handle, params_coils, data);
        }
    }
    if(res == 0)
    {
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                tcp_read_holding_registers_data.read_data.push_back(data[i]);
            }
        }
        else
        {
            if(param.num<=1)
            {
                tcp_read_holding_registers_data.read_data.push_back(hold_data);
            }
            else
            {
                for(int i=0;i<param.num*2;i++)
                {
                    tcp_read_holding_registers_data.read_data.push_back(data[i]);
                }
            }
        }
        tcp_read_holding_registers_data.state = true;
        this->Read_Modbus_TCP_Holding_Registers_Result->publish(tcp_read_holding_registers_data);
    }
    else
    {
        tcp_read_holding_registers_data.state = false;
        this->Read_Modbus_TCP_Holding_Registers_Result->publish(tcp_read_holding_registers_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_tcp_holding_registers error code is %d\n",res);
    }
}

void RmArm::Write_Modbus_TCP_Registers_Callback(const rm_ros_interfaces::msg::Modbustcpwriteparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_tcp_write_params_t param;
    std_msgs::msg::Bool tcp_write_TCP_registers_data_result;
    param.address = msg->address;
    strcpy(param.master_name, msg->master_name.c_str());
    strcpy(param.ip, msg->ip.c_str());
    param.port = msg->port;
    param.num = msg->num;
    // for(int i=0;i<param.num;i++){
    //     param.data[i] = msg->data[i];
    // }
    if(controller_type == 4)
    {
        if((param.num == int(msg->data.size()))&&(param.num<=100))
        {
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
        }
        else if(msg->data.size()<=100)
        {
            param.num = msg->data.size();
            for(int i=0;i<param.num;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_tcp_registers num is diff with data size use data size %d\n",param.num);
        }
        else if(msg->data.size()>100)
        {
            param.num = 100;
            for(int i=0;i<100;i++)
            {
                param.data[i] = msg->data[i];
            }
            RCLCPP_WARN (this->get_logger(),"The write_modbus_tcp_registers num is over 100 use 100\n");
        }
        
        res = Rm_Api.rm_write_modbus_tcp_registers(robot_handle, param);
    }
    else
    {
        rm_peripheral_read_write_params_t params_coils;
        params_coils.port = 3;
        params_coils.address = msg->address;
        int hold_data;
        // params_coils.device = msg->device;
        if(param.num<=1)
        {
            hold_data = msg->data[0];
            res = rm_write_single_register(robot_handle,params_coils, hold_data);
        }
        else
        {
            if(((int)(msg->data.size()/2) == param.num))
            {
                if(param.num<=10)
                params_coils.num = param.num;
                else if((param.num>10))
                {
                    params_coils.num = 10;
                }
            }
            else if((int)msg->data.size() != param.num)
            {
                if((msg->data.size()/2)<10)
                {
                    params_coils.num = (msg->data.size()/2);
                }
                else
                {
                    params_coils.num = 10;
                }
            }
            int hold_mul_data[20];
            for(int i=0;i<params_coils.num*2;i++)
            {
                hold_mul_data[i] = msg->data[i];
            }
            res = rm_write_registers(robot_handle,params_coils, hold_mul_data);
        }
    }
    if(res == 0)
    {
        tcp_write_TCP_registers_data_result.data = true;
        this->Write_Modbus_TCP_Registers_Result->publish(tcp_write_TCP_registers_data_result);
    }
    else
    {
        tcp_write_TCP_registers_data_result.data = false;
        this->Write_Modbus_TCP_Registers_Result->publish(tcp_write_TCP_registers_data_result);
        RCLCPP_INFO (this->get_logger(),"The write_modbus_tcp_registers error code is %d\n",res);
    }
}

void RmArm::Read_Modbus_TCP_Input_Registers_Callback(const rm_ros_interfaces::msg::Modbustcpreadparams::SharedPtr msg)
{
    int32_t res;
    // copy = msg;
    rm_modbus_tcp_read_params_t param;
    rm_ros_interfaces::msg::Modbusreaddata tcp_read_input_registers_data;
    param.address = msg->address;
    strcpy(param.master_name, msg->master_name.c_str());
    strcpy(param.ip, msg->ip.c_str());
    param.port = msg->port;
    param.num = msg->num;
    int data[100]; // 要读的数据的数量，数据长度不超过100
    int input_data;
    if(controller_type == 4)
    {
        if(param.num>100)
        {
            param.num = 100;
            RCLCPP_WARN (this->get_logger(),"The read_modbus_tcp_input_registers num is over 100 use 100\n");
        }
        res = Rm_Api.rm_read_modbus_tcp_input_registers(robot_handle, param, data);
    }
    else if(controller_type == 3)
    {
        rm_peripheral_read_write_params_t params_coils;
        
        params_coils.port = 3;
        params_coils.address = msg->address;
        // params_coils.device = msg->device;
        if(param.num<=1)
        {
            res = Rm_Api.rm_read_input_registers(robot_handle, params_coils, &input_data);
        }
        else
        {
            if(param.num>12)
            {
                param.num = 12;
            }
            params_coils.num = param.num;
            res = Rm_Api.rm_read_multiple_input_registers(robot_handle, params_coils, data);
        }
    }
    if(res == 0)
    {
        if(controller_type == 4)
        {
            for(int i=0;i<param.num;i++){
                tcp_read_input_registers_data.read_data.push_back(data[i]);
            }
        }
        else
        {
            if(param.num<=1)
            {
                tcp_read_input_registers_data.read_data.push_back(input_data);
            }
            else
            {
                for(int i=0;i<param.num*2;i++)
                {
                    tcp_read_input_registers_data.read_data.push_back(data[i]);
                }
            }
        }
        tcp_read_input_registers_data.state = true;
        this->Read_Modbus_TCP_Input_Registers_Result->publish(tcp_read_input_registers_data);
    }
    else
    {
        tcp_read_input_registers_data.state = false;
        this->Read_Modbus_TCP_Input_Registers_Result->publish(tcp_read_input_registers_data);
        RCLCPP_INFO (this->get_logger(),"The read_modbus_tcp_input_registers error code is %d\n",res);
    }
}

// ------------------------------------------Modbus相关 end------------------------------------------
void RmArm::Send_Project_Callback(const rm_ros_interfaces::msg::Sendproject::SharedPtr msg)   //文件下发
{
    int32_t res;
    std_msgs::msg::Bool Send_Project_result;
    rm_send_project_t project;
    int errline;
    strcpy(project.project_path,msg->project_path.c_str());
    project.project_path_len = msg->project_path_len;
    project.plan_speed = msg->plan_speed;
    project.only_save = msg->only_save;
    project.save_id = msg->save_id;
    project.step_flag = msg->step_flag;
    project.auto_start = msg->auto_start;
    project.project_type = msg->project_type;
    res = Rm_Api.rm_send_project(robot_handle, project, &errline);
    if(res == 0)
    {
        Send_Project_result.data = true;
        this->Send_Project_Result->publish(Send_Project_result);
    }
    else
    {
        Send_Project_result.data = false;
        this->Send_Project_Result->publish(Send_Project_result);
        RCLCPP_INFO (this->get_logger(),"The error code is %d\n",res);
        if(res == 1){
            if(errline ==0)
                RCLCPP_INFO (this->get_logger(),"The rm_send_project length of the verification data is incorrect");
            else if(errline == -1)
            {
                RCLCPP_INFO (this->get_logger(),"rm_send_project no error");
            }else{
                RCLCPP_INFO (this->get_logger(),"The rm_send_project number of problematic engineering lines：%d",errline);
            }
        }
        
    }
}
void RmArm::Get_Program_Run_State_Callback(const std_msgs::msg::Empty::SharedPtr msg)   //查询在线编程运行状态   
{
    int32_t res;
    copy = msg;
    rm_program_run_state_t run_state;
    rm_ros_interfaces::msg::Programrunstate get_program_run_state_result;
    res = Rm_Api.rm_get_program_run_state(robot_handle,&run_state);
    if(res == 0)
    {
        get_program_run_state_result.run_state = run_state.run_state;
        get_program_run_state_result.id = run_state.id;
        get_program_run_state_result.edit_id = run_state.edit_id;
        get_program_run_state_result.plan_num = run_state.plan_num;
        get_program_run_state_result.total_loop = run_state.total_loop;
        get_program_run_state_result.step_mode = run_state.step_mode;
        get_program_run_state_result.plan_speed = run_state.plan_speed;
        for(int i=0;i<run_state.total_loop;i++){
            get_program_run_state_result.loop_num[i] = run_state.loop_num[i];
            get_program_run_state_result.loop_cont[i] = run_state.loop_cont[i];
        }
        get_program_run_state_result.state = true;
        this->Get_Program_Run_State_Result->publish(get_program_run_state_result);
    }
    else
    {
        get_program_run_state_result.state = false;
        this->Get_Program_Run_State_Result->publish(get_program_run_state_result);
        RCLCPP_INFO (this->get_logger(),"Get_Program_Run_State error code is %d\n",res); 
    }
}


void RmArm::Arm_Start_Force_Position_Move_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{

    int32_t res;
    std_msgs::msg::Bool arm_start_force_result;
    copy = msg;
    // res = Rm_Api.Service_Start_Force_Position_Move(m_sockhand, true);
    res = Rm_Api.rm_start_force_position_move(robot_handle);
    if(res == 0)
    {
        arm_start_force_result.data = true;
        this->Start_Force_Position_Move_Result->publish(arm_start_force_result);
    }
    else
    {
        arm_start_force_result.data = false;
        this->Start_Force_Position_Move_Result->publish(arm_start_force_result);
    }
}

void RmArm::Arm_Stop_Force_Position_Move_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    int32_t res;
    std_msgs::msg::Bool arm_stop_force_result;
    copy = msg;
    // res = Rm_Api.Service_Stop_Force_Position_Move(m_sockhand, true);
    res = Rm_Api.rm_stop_force_position_move(robot_handle);
    if(res == 0)
    {
        arm_stop_force_result.data = true;
        this->Stop_Force_Position_Move_Result->publish(arm_stop_force_result);
    }
    else
    {
        arm_stop_force_result.data = false;
        this->Stop_Force_Position_Move_Result->publish(arm_stop_force_result);
    }
}

void RmArm::Arm_Force_Position_Move_Joint_Callback(const rm_ros_interfaces::msg::Forcepositionmovejoint::SharedPtr msg)
{
    int32_t res;
    float joint[7]{};
    int sensor;
    int mode;
    std_msgs::msg::Bool force_position_move_joint_result;
    int dir;
    float force;
    bool follow;
    if (!rm_driver::copy_joint_command(msg->joint, msg->dof, arm_dof_g, RAD_DEGREE, joint))
    {
        RCLCPP_ERROR(get_logger(), "%s rejected joint command: dof=%u, configured=%d, values=%zu",
                     __func__, msg->dof, arm_dof_g, msg->joint.size());
        return;
    }

    sensor = msg->sensor;
    mode = msg->mode;
    dir = msg->dir;
    force = msg->force;
    follow = msg->follow;
    // res = Rm_Api.Service_Force_Position_Move_Joint(m_sockhand, joint, sensor, mode, dir, force, follow);
    res = Rm_Api.rm_force_position_move_joint(robot_handle, joint, sensor, mode, dir, force, follow);
    if(res != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Arm force position move joint error code is %d\n",res);
    }
}

// void RmArm::Arm_Force_Position_Move_Joint_75_Callback(const rm_ros_interfaces::msg::Forcepositionmovejoint75::SharedPtr msg)
// {
//     int32_t res;
//     float joint[7];
//     byte sensor;
//     byte mode;
//     std_msgs::msg::Bool force_position_move_joint_result;
//     int dir;
//     float force;
//     bool follow;
//     for(int i = 0;i<7;i++)
//     {
//         joint[i] = msg->joint[i]  * RAD_DEGREE;
//     }
//     sensor = msg->sensor;
//     mode = msg->mode;
//     dir = msg->dir;
//     force = msg->force;
//     follow = msg->follow;
//     res = Rm_Api.Service_Force_Position_Move_Joint(m_sockhand, joint, sensor, mode, dir, force, follow);
//     if(res != 0)
//     {
//         RCLCPP_INFO (this->get_logger(),"Arm force position move joint error code is %d\n",res);
//     }
// }

void RmArm::Arm_Force_Position_Move_Pose_Callback(const rm_ros_interfaces::msg::Forcepositionmovepose::SharedPtr msg)
{
    int32_t res;
    rm_pose_t joint_pose;
    int sensor;
    int mode;
    rm_quat_t qua;
    rm_euler_t euler;
    int dir;
    float force;
    bool follow;
    qua.w = msg->pose.orientation.w;
    qua.x = msg->pose.orientation.x;
    qua.y = msg->pose.orientation.y;
    qua.z = msg->pose.orientation.z;
    // euler = Rm_Api.Service_Algo_Quaternion2Euler(qua);
    euler = Rm_Api.rm_algo_quaternion2euler(qua);
    joint_pose.position.x = msg->pose.position.x;
    joint_pose.position.y = msg->pose.position.y;
    joint_pose.position.z = msg->pose.position.z;
    joint_pose.euler.rx = euler.rx;
    joint_pose.euler.ry = euler.ry;
    joint_pose.euler.rz = euler.rz;
    sensor = msg->sensor;
    mode = msg->mode;
    dir = msg->dir;
    force = msg->force;
    follow = msg->follow;
    // res = Rm_Api.Service_Force_Position_Move_Pose(m_sockhand, joint_pose, sensor, mode, dir, force, follow);
    res = Rm_Api.rm_force_position_move_pose(robot_handle, joint_pose, sensor, mode, dir, force, follow);
    if(res != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Arm force position move pose error code is %d\n",res);
    }
}

void RmArm::Arm_Force_Position_Move_Callback(const rm_ros_interfaces::msg::Forcepositionmove::SharedPtr msg)
{
    int16_t res = 0;
    rm_force_position_move_t rm_force_position_move{};
    if (!rm_driver::set_force_position_joints(msg->flag, msg->joint, arm_dof_g,
                                              rm_force_position_move.joint))
    {
        RCLCPP_ERROR(get_logger(), "Invalid force-position command: flag=%u, axes=%d, values=%zu",
                     msg->flag, arm_dof_g, msg->joint.size());
        return;
    }
    rm_quat_t qua;
    rm_euler_t euler;
    qua.w = msg->pose.orientation.w;
    qua.x = msg->pose.orientation.x;
    qua.y = msg->pose.orientation.y;
    qua.z = msg->pose.orientation.z;
    rm_force_position_move.flag = msg->flag;
    rm_force_position_move.pose.position.x = msg->pose.position.x;
    rm_force_position_move.pose.position.y = msg->pose.position.y;
    rm_force_position_move.pose.position.z = msg->pose.position.z;
    rm_force_position_move.pose.quaternion.w = msg->pose.orientation.w;
    rm_force_position_move.pose.quaternion.x = msg->pose.orientation.x;
    rm_force_position_move.pose.quaternion.y = msg->pose.orientation.y;
    rm_force_position_move.pose.quaternion.z = msg->pose.orientation.z;
    euler = Rm_Api.rm_algo_quaternion2euler(qua);
    rm_force_position_move.pose.euler.rx = euler.rx;
    rm_force_position_move.pose.euler.ry = euler.ry;
    rm_force_position_move.pose.euler.rz = euler.rz;
    rm_force_position_move.sensor = msg->sensor;
    rm_force_position_move.mode = msg->mode;
    rm_force_position_move.follow = msg->follow;
    for(int i = 0;i<6;i++)
    {
    rm_force_position_move.control_mode[i] = msg->control_mode[i];
    rm_force_position_move.desired_force[i] = msg->desired_force[i];
    rm_force_position_move.limit_vel[i] = msg->limit_vel[i];
    }
    rm_force_position_move.trajectory_mode = msg->trajectory_mode;
    rm_force_position_move.radio = msg->radio;
    // euler = Rm_Api.Service_Algo_Quaternion2Euler(qua);
    // res = Rm_Api.Service_Force_Position_Move_Pose(m_sockhand, joint_pose, sensor, mode, dir, force, follow);
    res = Rm_Api.rm_force_position_move(robot_handle, rm_force_position_move);
    if(res != 0)
    {
        RCLCPP_INFO (this->get_logger(),"Arm force position move error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Force_Postion_Callback(const rm_ros_interfaces::msg::Setforceposition::SharedPtr msg)
{
    int32_t res;
    std_msgs::msg::Bool arm_set_force_postion_result;
    int sensor;
    int mode;
    int direction;
    int N;
    // bool block;
    sensor = msg->sensor;
    mode = msg->mode;
    direction = msg->direction;
    N = msg->n;
    // block = msg->block;
    // res = Rm_Api.Service_Set_Force_Postion(m_sockhand, sensor, mode, direction, N, block);
    res = Rm_Api.rm_set_force_position(robot_handle, sensor, mode, direction, N);
    if(res == 0)
    {
        arm_set_force_postion_result.data = true;
        this->Set_Force_Postion_Result->publish(arm_set_force_postion_result);
    }
    else
    {
        arm_set_force_postion_result.data = false;
        this->Set_Force_Postion_Result->publish(arm_set_force_postion_result);
        RCLCPP_INFO (this->get_logger(),"Arm_set_force_postion_callback error code is %d\n",res);
    }
}
void RmArm::Arm_Stop_Force_Postion_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    int32_t res;
    std_msgs::msg::Bool arm_stop_force_postion_result;
    // bool block;
    // block = msg->data;
    // res = Rm_Api.Service_Stop_Force_Postion(m_sockhand, block);
    res = Rm_Api.rm_stop_force_position(robot_handle);
    if(res == 0)
    {
        arm_stop_force_postion_result.data = true;
        this->Stop_Force_Postion_Result->publish(arm_stop_force_postion_result);
    }
    else
    {
        arm_stop_force_postion_result.data = false;
        this->Stop_Force_Postion_Result->publish(arm_stop_force_postion_result);
        RCLCPP_INFO (this->get_logger(),"Arm stop force postion error code is %d\n",res);
    }
}

void RmArm::Arm_Change_Work_Frame_Callback(const std_msgs::msg::String::SharedPtr msg)
{
    //FRAME_NAME work_frame;
    std::unique_lock<std::mutex> guard(guard_frame_mutex_, std::try_to_lock);
    if (!guard.owns_lock()) {
        Change_Work_Frame_Result->publish(std_msgs::msg::Bool{});
        return;
    }
    const char *work_name=msg->data.c_str();
    int32_t res;
    std_msgs::msg::Bool arm_change_work_frame_result;
    // strcpy(*work_name, msg->data.c_str());
    // res = Rm_Api.Service_Change_Work_Frame(m_sockhand, work_frame.name, RM_BLOCK);
    res = Rm_Api.rm_change_work_frame(robot_handle, work_name);
    if(res == 0)
    {
        arm_change_work_frame_result.data = true;
        this->Change_Work_Frame_Result->publish(arm_change_work_frame_result);
    }
    else
    {
        arm_change_work_frame_result.data = false;
        this->Change_Work_Frame_Result->publish(arm_change_work_frame_result);
        RCLCPP_INFO(this->get_logger(),"Arm_change_work_frame_callback error code is %d\n",res);
    }
}
void RmArm::Arm_Change_Tool_Frame_Callback(const std_msgs::msg::String::SharedPtr msg)
{
    //FRAME_NAME work_frame;
    std::unique_lock<std::mutex> guard(guard_frame_mutex_, std::try_to_lock);
    if (!guard.owns_lock()) {
        Change_Tool_Frame_Result->publish(std_msgs::msg::Bool{});
        return;
    }
    const char *tool_name=msg->data.c_str();
    int32_t res;
    std_msgs::msg::Bool arm_change_tool_frame_result;
    // strcpy(*work_name, msg->data.c_str());
    // res = Rm_Api.Service_Change_Work_Frame(m_sockhand, work_frame.name, RM_BLOCK);
    res = Rm_Api.rm_change_tool_frame(robot_handle, tool_name);
    if(res == 0)
    {
        arm_change_tool_frame_result.data = true;
        this->Change_Tool_Frame_Result->publish(arm_change_tool_frame_result);
    }
    else
    {
        arm_change_tool_frame_result.data = false;
        this->Change_Tool_Frame_Result->publish(arm_change_tool_frame_result);
        RCLCPP_INFO(this->get_logger(),"Arm_change_tool_frame_callback error code is %d\n",res);
    }
}

void RmArm::Arm_Get_Curr_WorkFrame_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    //FRAME frame;
    rm_frame_t work_frame;
    int32_t res;
    std_msgs::msg::String curr_frame;
    std_msgs::msg::Bool arm_change_work_frame_result;
    copy = msg;
    // memset(frame.frame_name.name,'\0',sizeof(frame.frame_name.name));
    // res = Rm_Api.Service_Get_Current_Work_Frame(m_sockhand, &frame);
    res = Rm_Api.rm_get_current_work_frame(robot_handle, &work_frame);
    if(res == 0)
    {
        curr_frame.data = work_frame.frame_name;
        this->Get_Curr_WorkFrame_Result->publish(curr_frame);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm_get_curr_workFrame_callback error code is %d\n",res);
    }
}

void RmArm::Arm_Get_Current_Tool_Frame_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    //FRAME frame;
    rm_frame_t tool_frame;
    int32_t res;
    std_msgs::msg::String curr_frame;
    std_msgs::msg::Bool arm_change_work_frame_result;
    copy = msg;
    //memset(frame.frame_name.name,'\0',sizeof(frame.frame_name.name));
    // res = Rm_Api.Service_Get_Current_Tool_Frame(m_sockhand, &frame);
    res = Rm_Api.rm_get_current_tool_frame(robot_handle, &tool_frame);
    if(res == 0)
    {
        curr_frame.data = tool_frame.frame_name;
        this->Get_Current_Tool_Frame_Result->publish(curr_frame);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm_get_curr_workFrame_callback error code is %d\n",res);
    }
}

void RmArm::Arm_Get_All_Tool_Frame_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    // FRAME_NAME name[10];
    rm_frame_name_t frame_names[10] = {0};
    int32_t res;
    rm_ros_interfaces::msg::Getallframe all_tool_frame;
    int len=-1;
    copy = msg;
    int i;
    res = Rm_Api.rm_get_total_tool_frame(robot_handle, frame_names, &len);
    if(res == 0 && len <= 10)
    {
        for(i = 0;i<len;i++)
        {
            // RCLCPP_INFO (this->get_logger(),"Arm all tool frame is %s\n",frame_names[i].name);
            all_tool_frame.frame_name[i] =std::string(frame_names[i].name);
        }
        for(i = len;i<10;i++)
        {
            all_tool_frame.frame_name[i] = "";
        }
        this->Get_All_Tool_Frame_Result->publish(all_tool_frame);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm_get_all_tool_frame_callback error code is %d\n",res);
    }
}

void RmArm::Arm_Get_All_Work_Frame_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    // char name[10];
    rm_frame_name_t frame_names[10] = {0}; 
    int32_t res;
    rm_ros_interfaces::msg::Getallframe all_work_frame;
    int len=-1;
    int i;
    // for(i = 0;i<=9;i++)
    // {
    //     memset(name[i].name,'\0',sizeof(name[i].name));
    // }
    copy = msg;
    // res = Rm_Api.Service_Get_All_Work_Frame(m_sockhand, name, &len);
    res = Rm_Api.rm_get_total_work_frame(robot_handle, frame_names, &len);
    if(res == 0 && len <= 10)
    {
        for(i = 0;i<=len;i++)
        {
            all_work_frame.frame_name[i] = std::string(frame_names[i].name);
        }
        for(i = len;i<10;i++)
        {
            all_work_frame.frame_name[i] = "";
        }
        this->Get_All_Work_Frame_Result->publish(all_work_frame);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm_get_all_work_frame_callback error code is %d\n",res);
    }
}


void RmArm::Arm_Set_Tool_Voltage_Callback(const std_msgs::msg::UInt16::SharedPtr msg)
{
    int type;
    int32_t res;
    std_msgs::msg::Bool arm_set_tool_voltage_result;
    type = msg->data;
    // res = Rm_Api.Service_Set_Tool_Voltage(m_sockhand, type, RM_BLOCK);
    res = Rm_Api.rm_set_tool_voltage(robot_handle, type);
    if(res == 0)
    {
        arm_set_tool_voltage_result.data = true;
        this->Set_Tool_Voltage_Result->publish(arm_set_tool_voltage_result);
    }
    else
    {
        arm_set_tool_voltage_result.data = false;
        this->Set_Tool_Voltage_Result->publish(arm_set_tool_voltage_result);
        RCLCPP_INFO (this->get_logger(),"Arm set tool voltage error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Joint_Err_Clear_Callback(const rm_ros_interfaces::msg::Jointerrclear::SharedPtr msg)
{
    int joint_num;
    // bool block;
    int32_t res;
    std_msgs::msg::Bool set_joint_err_clear_result;
    joint_num = msg->joint_num;
    // block = msg->block;
    // res = Rm_Api.Service_Set_Joint_Err_Clear(m_sockhand, joint_num, block);
    res = Rm_Api.rm_set_joint_clear_err(robot_handle, joint_num);

    if(res == 0)
    {
        set_joint_err_clear_result.data = true;
        this->Set_Joint_Err_Clear_Result->publish(set_joint_err_clear_result);
    }
    else
    {
        set_joint_err_clear_result.data = false;
        this->Set_Joint_Err_Clear_Result->publish(set_joint_err_clear_result);
        RCLCPP_INFO (this->get_logger(),"Arm set joint err clear callback error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Gripper_Pick_On_Callback(const rm_ros_interfaces::msg::Gripperpick::SharedPtr msg)
{
    int speed;
    int force;
    bool block;
    int timeout;
    int32_t res;
    std_msgs::msg::Bool set_gripper_pick_on_result;
    speed = msg->speed;
    force = msg->force;
    block = msg->block;
    timeout = msg->timeout;
    // res = Rm_Api.Service_Set_Gripper_Pick_On(m_sockhand, speed, force, block, timeout);
    res = Rm_Api.rm_set_gripper_pick_on(robot_handle, speed, force, block, timeout);
    if(res == 0)
    {
        set_gripper_pick_on_result.data = true;
        this->Set_Gripper_Pick_On_Result->publish(set_gripper_pick_on_result);
    }
    else
    {
        set_gripper_pick_on_result.data = false;
        this->Set_Gripper_Pick_On_Result->publish(set_gripper_pick_on_result);
        RCLCPP_INFO (this->get_logger(),"Arm set gripper pick on error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Gripper_Pick_Callback(const rm_ros_interfaces::msg::Gripperpick::SharedPtr msg)
{
    int speed;
    int force;
    bool block;
    int timeout;
    int32_t res;
    std_msgs::msg::Bool set_gripper_pick_result;
    speed = msg->speed;
    force = msg->force;
    block = msg->block;
    timeout = msg->timeout;
    // res = Rm_Api.Service_Set_Gripper_Pick(m_sockhand, speed, force, block, timeout);
    res = Rm_Api.rm_set_gripper_pick(robot_handle, speed, force, block, timeout);
    if(res == 0)
    {
        set_gripper_pick_result.data = true;
        this->Set_Gripper_Pick_Result->publish(set_gripper_pick_result);
    }
    else
    {
        set_gripper_pick_result.data = false;
        this->Set_Gripper_Pick_Result->publish(set_gripper_pick_result);
        RCLCPP_INFO (this->get_logger(),"Arm set gripper pick error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Gripper_Position_Callback(const rm_ros_interfaces::msg::Gripperset::SharedPtr msg)
{
    int position;
    bool block;
    int timeout;
    int32_t res;
    std_msgs::msg::Bool set_gripper_position_result;
    position = msg->position;
    block = msg->block;
    timeout = msg->timeout;
    // res = Rm_Api.Service_Set_Gripper_Position(m_sockhand, position, block, timeout);
    res = Rm_Api.rm_set_gripper_position(robot_handle, position, block, timeout);
    if(res == 0)
    {
        set_gripper_position_result.data = true;
        this->Set_Gripper_Position_Result->publish(set_gripper_position_result);
    }
    else
    {
        set_gripper_position_result.data = false;
        this->Set_Gripper_Position_Result->publish(set_gripper_position_result);
        RCLCPP_INFO (this->get_logger(),"Arm set gripper position error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Posture_Callback(const rm_ros_interfaces::msg::Handposture::SharedPtr msg)
{
    int posture_num;
    bool block;
    int timeout;
    int32_t res;
    std_msgs::msg::Bool set_hand_posture_result;
    posture_num = msg->posture_num;
    block = msg->block;
    timeout = msg->timeout;
    // res = Rm_Api.Service_Set_Hand_Posture(m_sockhand, posture_num, block);
    res = Rm_Api.rm_set_hand_posture(robot_handle, posture_num, block, timeout);
    if(res == 0)
    {
        set_hand_posture_result.data = true;
        this->Set_Hand_Posture_Result->publish(set_hand_posture_result);
    }
    else
    {
        set_hand_posture_result.data = false;
        this->Set_Hand_Posture_Result->publish(set_hand_posture_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand posture error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Seq_Callback(const rm_ros_interfaces::msg::Handseq::SharedPtr msg)
{
    int seq_num;
    bool block;
    int timeout;
    int32_t res;
    std_msgs::msg::Bool set_hand_seq_result;
    seq_num = msg->seq_num;
    block = msg->block;
    timeout = msg->timeout;
    // res = Rm_Api.Service_Set_Hand_Seq(m_sockhand, seq_num, block);
    res = Rm_Api.rm_set_hand_seq(robot_handle, seq_num, block, timeout);
    if(res == 0)
    {
        set_hand_seq_result.data = true;
        this->Set_Hand_Seq_Result->publish(set_hand_seq_result);
    }
    else
    {
        set_hand_seq_result.data = false;
        this->Set_Hand_Seq_Result->publish(set_hand_seq_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand seq error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Angle_Callback(const rm_ros_interfaces::msg::Handangle::SharedPtr msg)
{
    int angle[6];
    bool block;
    int32_t res;
    std_msgs::msg::Bool set_hand_angle_result;
    for(int i = 0;i<6;i++)
    {
        angle[i] = msg->hand_angle[i];
    }
    block = msg->block;
    //res = Rm_Api.Service_Set_Hand_Angle(m_sockhand, angle, block);
    res = Rm_Api.rm_set_hand_angle(robot_handle, angle, block, 2);
    
    if(res == 0)
    {
        set_hand_angle_result.data = true;
        this->Set_Hand_Angle_Result->publish(set_hand_angle_result);
    }
    else
    {
        set_hand_angle_result.data = false;
        this->Set_Hand_Angle_Result->publish(set_hand_angle_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand angle error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Speed_Callback(const rm_ros_interfaces::msg::Handspeed::SharedPtr msg)
{
    int speed;
    //bool block;
    int32_t res;
    std_msgs::msg::Bool set_hand_speed_result;
    speed = msg->hand_speed;
    // block = msg->block;
    // res = Rm_Api.Service_Set_Hand_Speed(m_sockhand, speed, block);
    res = Rm_Api.rm_set_hand_speed(robot_handle, speed);
    if(res == 0)
    {
        set_hand_speed_result.data = true;
        this->Set_Hand_Speed_Result->publish(set_hand_speed_result);
    }
    else
    {
        set_hand_speed_result.data = false;
        this->Set_Hand_Speed_Result->publish(set_hand_speed_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand speed error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Force_Callback(const rm_ros_interfaces::msg::Handforce::SharedPtr msg)
{
    int force;
    // bool block;
    int32_t res;
    std_msgs::msg::Bool set_hand_force_result;
    force = msg->hand_force;
    // block = msg->block;
    // res = Rm_Api.Service_Set_Hand_Force(m_sockhand, force, block);
    res = Rm_Api.rm_set_hand_force(robot_handle, force);
    if(res == 0)
    {
        set_hand_force_result.data = true;
        this->Set_Hand_Force_Result->publish(set_hand_force_result);
    }
    else
    {
        set_hand_force_result.data = false;
        this->Set_Hand_Force_Result->publish(set_hand_force_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand force error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Follow_Angle_Callback(const rm_ros_interfaces::msg::Handangle::SharedPtr msg)
{
    int angle[6];
    int block;
    int32_t res;
    std_msgs::msg::Bool set_hand_angle_result;
    for(int i = 0;i<6;i++)
    {
        angle[i] = msg->hand_angle[i];
    }
    block = msg->block;
    // res = Rm_Api.Service_Set_Hand_Follow_Angle(m_sockhand, angle, block);
    res = Rm_Api.rm_set_hand_follow_angle(robot_handle, angle, block);
    if(res == 0)
    {
        set_hand_angle_result.data = true;
        this->Set_Hand_Follow_Angle_Result->publish(set_hand_angle_result);
    }
    else
    {
        set_hand_angle_result.data = false;
        this->Set_Hand_Follow_Angle_Result->publish(set_hand_angle_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand follow angle error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Hand_Follow_Pos_Callback(const rm_ros_interfaces::msg::Handangle::SharedPtr msg)
{
    int pos[6];
    int block;
    int32_t res;
    std_msgs::msg::Bool set_hand_pos_result;
    for(int i = 0;i<6;i++)
    {
        pos[i] = msg->hand_angle[i];
    }
    block = msg->block;
    // res = Rm_Api.Service_Set_Hand_Follow_Pos(m_sockhand, pos, block);
    res = Rm_Api.rm_set_hand_follow_pos(robot_handle, pos, block);
    if(res == 0)
    {
        set_hand_pos_result.data = true;
        this->Set_Hand_Follow_Pos_Result->publish(set_hand_pos_result);
    }
    else
    {
        set_hand_pos_result.data = false;
        this->Set_Hand_Follow_Pos_Result->publish(set_hand_pos_result);
        RCLCPP_INFO (this->get_logger(),"Arm set hand follow angle error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Lift_Speed_Callback(const rm_ros_interfaces::msg::Liftspeed::SharedPtr msg)
{
    int speed;
    int32_t res;
    std_msgs::msg::Bool set_lift_speed_result;
    speed = msg->speed;
    // res = Rm_Api.Service_Set_Lift_Speed(m_sockhand, speed);
    res = Rm_Api.rm_set_lift_speed(robot_handle, speed);
    if(res == 0)
    {
        set_lift_speed_result.data = true;
        this->Set_Lift_Speed_Result->publish(set_lift_speed_result);
    }
    else
    {
        set_lift_speed_result.data = false;
        this->Set_Lift_Speed_Result->publish(set_lift_speed_result);
        RCLCPP_INFO (this->get_logger(),"Arm set lift speed result error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Lift_Height_Callback(const rm_ros_interfaces::msg::Liftheight::SharedPtr msg)
{
    int speed;
    int height;
    bool block;
    int32_t res;
    std_msgs::msg::Bool set_lift_height_result;
    speed = msg->speed;
    height = msg->height;
    block = msg->block;
    // res = Rm_Api.Service_Set_Lift_Height(m_sockhand, height, speed, block);
    res = Rm_Api.rm_set_lift_height(robot_handle, speed, height, block);
    if(res == 0)
    {
        set_lift_height_result.data = true;
        this->Set_Lift_Height_Result->publish(set_lift_height_result);
    }
    else
    {
        set_lift_height_result.data = false;
        this->Set_Lift_Height_Result->publish(set_lift_height_result);
        RCLCPP_INFO (this->get_logger(),"Arm set lift height result error code is %d\n",res);
    }
}

void RmArm::Arm_Get_Lift_State_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    // int current;
    // int height;
    // int err_flag;
    // int mode;
    int32_t res;
    rm_ros_interfaces::msg::Liftstate lift_state;
    rm_expand_state_t state;
    copy = msg;
    // res = Rm_Api.Service_Get_Lift_State(m_sockhand, &height, &current, &err_flag, &mode);
    res = Rm_Api.rm_get_lift_state(robot_handle, &state);
    if(res == 0)
    {
        lift_state.current = state.current;
        lift_state.height = state.pos;
        lift_state.err_flag = state.err_flag;
        lift_state.mode = state.mode;
        // lift_state.current = current;
        // lift_state.height = height;
        // lift_state.err_flag = err_flag;
        // lift_state.mode = mode;
        this->Get_Lift_State_Result->publish(lift_state);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm set lift state result error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Expand_Speed_Callback(const std_msgs::msg::Int32::SharedPtr msg)
{
    int speed;
    int32_t res;
    std_msgs::msg::Bool set_expand_speed_result;
    speed = msg->data;
    // res = Rm_Api.Service_Set_Expand_Speed(m_sockhand, speed);
    res = Rm_Api.rm_set_expand_speed(robot_handle, speed);
    if(res == 0)
    {
        set_expand_speed_result.data = true;
        this->Set_Expand_Speed_Result->publish(set_expand_speed_result);
    }
    else
    {
        set_expand_speed_result.data = false;
        this->Set_Expand_Speed_Result->publish(set_expand_speed_result);
        RCLCPP_INFO (this->get_logger(),"Arm set expand speed result error code is %d\n",res);
    }
}

void RmArm::Arm_Set_Expand_Pos_Callback(const rm_ros_interfaces::msg::Expandpos::SharedPtr msg)
{
    int pose;
    int speed;
    bool block;
    int32_t res;
    std_msgs::msg::Bool set_expand_height_result;
    pose = msg->pos;
    block = msg->block;
    speed = msg->speed;
    // res = Rm_Api.Service_Set_Expand_Height(m_sockhand, height, speed, block);
    res = Rm_Api.rm_set_expand_pos(robot_handle, speed, pose, block);
    if(res == 0)
    {
        set_expand_height_result.data = true;
        this->Set_Expand_Pos_Result->publish(set_expand_height_result);
    }
    else
    {
        set_expand_height_result.data = false;
        this->Set_Expand_Pos_Result->publish(set_expand_height_result);
        RCLCPP_INFO (this->get_logger(),"Arm set expand height result error code is %d\n",res);
    }
}


void RmArm::Arm_Get_Expand_State_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    // int current;
    // int height;
    // int err_flag;
    // int mode;
    int32_t res;
    rm_ros_interfaces::msg::Expandstate expand_state;
    rm_expand_state_t state;
    copy = msg;
    // res = Rm_Api.Service_Get_Expand_State(m_sockhand, &height, &current, &err_flag, &mode);
    res = Rm_Api.rm_get_expand_state(robot_handle, &state);
    if(res == 0)
    {
        expand_state.current = state.current;
        expand_state.pos = state.pos;
        expand_state.err_flag = state.err_flag;
        expand_state.mode = state.mode;
        // expand_state.current = current;
        // expand_state.height = height;
        // expand_state.err_flag = err_flag;
        // expand_state.mode = mode;
        this->Get_Expand_State_Result->publish(expand_state);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm set expand state result error code is %d\n",res);
    }
}

void RmArm::Arm_Get_Current_Arm_State_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    rm_pose_t pose;
    // float joint[7];
    // u_int16_t Err;
    // u_int8_t Err_len;
    rm_current_arm_state_t  current_state;
    int32_t res;
    copy = msg;
    std_msgs::msg::Bool get_current_arm_State_result;
    rm_euler_t euler;
    rm_quat_t quat;
    int i;
    // res = Rm_Api.Service_Get_Current_Arm_State(m_sockhand, joint, &pose, &Err, &Err_len);
    res = Rm_Api.rm_get_current_arm_state(robot_handle, &current_state);
    if(res == 0)
    {
        pose = current_state.pose;
        
        Arm_original_state.dof = 6;
        Arm_state.dof = 6;
        for(i=0;i<6;i++)
        {
            Arm_original_state.joint[i] = current_state.joint[i];
            Arm_state.joint[i] = current_state.joint[i] * DEGREE_RAD;
        }
        if(arm_dof_g == 7)
        {
            Arm_original_state.joint[6] = current_state.joint[6];
            Arm_state.joint[6] = current_state.joint[6] * DEGREE_RAD;
            Arm_original_state.dof = 7;
            Arm_state.dof = 7;
        }
        
        Arm_original_state.pose[0] = pose.position.x;
        Arm_original_state.pose[1] = pose.position.y;
        Arm_original_state.pose[2] = pose.position.z;
        Arm_original_state.pose[3] = pose.euler.rx;
        Arm_original_state.pose[4] = pose.euler.ry;
        Arm_original_state.pose[5] = pose.euler.rz;
        Arm_original_state.err = *current_state.err.err;
        Arm_original_state.err_len = current_state.err.err_len;
        this->Get_Current_Arm_Original_State_Result->publish(Arm_original_state);

        euler.rx = pose.euler.rx;
        euler.ry = pose.euler.ry;
        euler.rz = pose.euler.rz;
        // quat = Rm_Api.Service_Algo_Euler2Quaternion(euler);
        quat = Rm_Api.rm_algo_euler2quaternion(euler);
        Arm_state.pose.orientation.w = quat.w;
        Arm_state.pose.orientation.x = quat.x;
        Arm_state.pose.orientation.y = quat.y;
        Arm_state.pose.orientation.z = quat.z;
        Arm_state.pose.position.x = pose.position.x;
        Arm_state.pose.position.y = pose.position.y;
        Arm_state.pose.position.z = pose.position.z;
        Arm_state.err = *current_state.err.err;
        Arm_state.err_len = current_state.err.err_len;
        this->Get_Current_Arm_State_Result->publish(Arm_state);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm get current arm state error code is %d\n",res);
    }
}

void RmArm::Arm_Clear_Force_Data_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    // bool block;
    int32_t res;
    std_msgs::msg::Bool clear_force_data_result;
    // block = msg->data;
    // res = Rm_Api.Service_Clear_Force_Data(m_sockhand, block);
    res = Rm_Api.rm_clear_force_data(robot_handle);
    
    if(res == 0)
    {
        clear_force_data_result.data = true;
        this->Clear_Force_Data_Result->publish(clear_force_data_result);
    }
    else
    {
        clear_force_data_result.data = false;
        this->Clear_Force_Data_Result->publish(clear_force_data_result);
        RCLCPP_INFO (this->get_logger(),"Arm clear force data error code is %d\n",res);
    }
}
void RmArm::Arm_Clear_System_Err_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    copy = msg;
    // bool block;
    int32_t res;
    std_msgs::msg::Bool clear_system_err_result;
    // block = msg->data;
    // res = Rm_Api.Service_Clear_Force_Data(m_sockhand, block);
    res = Rm_Api.rm_clear_system_err(robot_handle);
    
    if(res == 0)
    {
        clear_system_err_result.data = true;
        this->Clear_System_Err_Result->publish(clear_system_err_result);
    }
    else
    {
        clear_system_err_result.data = false;
        this->Clear_System_Err_Result->publish(clear_system_err_result);
        RCLCPP_INFO (this->get_logger(),"Arm clear system err code is %d\n",res);
    }
}


void RmArm::Arm_Get_Force_Data_Callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    rm_ros_interfaces::msg::Sixforce force;
    rm_ros_interfaces::msg::Sixforce zero_force;
    rm_ros_interfaces::msg::Sixforce work_zero;
    rm_ros_interfaces::msg::Sixforce tool_zero;
    // float force_data[6];
    // float zero_force_data[6];
    // float work_zero_data[6];
    // float tool_zero_data[6];
    rm_force_data_t data;
    copy = msg;
    int32_t res;
    // res = Rm_Api.Service_Get_Force_Data(m_sockhand, force_data, zero_force_data, work_zero_data, tool_zero_data);
    res = Rm_Api.rm_get_force_data(robot_handle, &data);
    if(res == 0)
    {
        force.force_fx = data.force_data[0];
        force.force_fy = data.force_data[1];
        force.force_fz = data.force_data[2];
        force.force_mx = data.force_data[3];
        force.force_my = data.force_data[4];
        force.force_mz = data.force_data[5];
        Get_Force_Data_Result->publish(force);
        zero_force.force_fx = data.zero_force_data[0];
        zero_force.force_fy = data.zero_force_data[1];
        zero_force.force_fz = data.zero_force_data[2];
        zero_force.force_mx = data.zero_force_data[3];
        zero_force.force_my = data.zero_force_data[4];
        zero_force.force_mz = data.zero_force_data[5];
        Get_Zero_Force_Result->publish(zero_force);
        work_zero.force_fx = data.work_zero_force_data[0];
        work_zero.force_fy = data.work_zero_force_data[1];
        work_zero.force_fz = data.work_zero_force_data[2];
        work_zero.force_mx = data.work_zero_force_data[3];
        work_zero.force_my = data.work_zero_force_data[4];
        work_zero.force_mz = data.work_zero_force_data[5];
        Get_Work_Zero_Result->publish(work_zero);
        tool_zero.force_fx = data.tool_zero_force_data[0];
        tool_zero.force_fy = data.tool_zero_force_data[1];
        tool_zero.force_fz = data.tool_zero_force_data[2];
        tool_zero.force_mx = data.tool_zero_force_data[3];
        tool_zero.force_my = data.tool_zero_force_data[4];
        tool_zero.force_mz = data.tool_zero_force_data[5];
        Get_Tool_Zero_Result->publish(tool_zero);
    }
    else
    {
        RCLCPP_INFO (this->get_logger(),"Arm get force data error code is %d\n",res);
    }
}

namespace
{
rm_driver::UdpFeedback udp_feedback;
}

void Udp_Robot_Status_Callback(rm_realtime_arm_joint_state_t data)
{
    udp_feedback.push(data);
}

void UdpPublisherNode::udp_timer_callback()
{
    rm_driver::UdpSample sample;
    if (!udp_feedback.take(sample)) {
        return;
    }

    const auto options = realtime_push_settings.current().custom_config;
    const auto &frame = sample.frame;
    const auto &joints = frame.joint_status;
    udp_joint_error_code_.dof = arm_dof_g;
    for (size_t i = 0; i < udp_real_joint_.position.size(); ++i) {
        udp_real_joint_.position[i] = joints.joint_position[i] * DEGREE_RAD;
        udp_joint_error_code_.joint_error[i] = joints.joint_err_code[i];
        udp_joint_current_.joint_current[i] = joints.joint_current[i];
        udp_joint_en_flag_.joint_en_flag[i] = joints.joint_en_flag[i];
        udp_joint_speed_.joint_speed[i] = joints.joint_speed[i];
        udp_joint_temperature_.joint_temperature[i] = joints.joint_temperature[i];
        udp_joint_voltage_.joint_voltage[i] = joints.joint_voltage[i];
    }
    udp_rm_err_.err_len = frame.err.err_len;
    udp_rm_err_.err.assign(frame.err.err, frame.err.err + frame.err.err_len);
    Rm_Err_Result->publish(udp_rm_err_);
    udp_real_joint_.header.stamp = rclcpp::Time(sample.stamp_ns);
    Joint_Position_Result->publish(udp_real_joint_);
    Joint_Error_Code_Result->publish(udp_joint_error_code_);
    std_msgs::msg::Bool feedback_valid;
    feedback_valid.data = true;
    Udp_Feedback_Valid_Result->publish(feedback_valid);
    Joint_Current_Result->publish(udp_joint_current_);
    Joint_En_Flag_Result->publish(udp_joint_en_flag_);
    Joint_Temperature_Result->publish(udp_joint_temperature_);
    Joint_Voltage_Result->publish(udp_joint_voltage_);
    if (options.joint_speed == 1) {
        Joint_Speed_Result->publish(udp_joint_speed_);
    }

    const auto &pose = frame.waypoint;
    udp_arm_pose_.position.x = pose.position.x;
    udp_arm_pose_.position.y = pose.position.y;
    udp_arm_pose_.position.z = pose.position.z;
    udp_arm_pose_.orientation.w = pose.quaternion.w;
    udp_arm_pose_.orientation.x = pose.quaternion.x;
    udp_arm_pose_.orientation.y = pose.quaternion.y;
    udp_arm_pose_.orientation.z = pose.quaternion.z;
    Arm_Position_Result->publish(udp_arm_pose_);
    udp_joint_pose_euler_.euler = {pose.euler.rx, pose.euler.ry, pose.euler.rz};
    udp_joint_pose_euler_.position = {pose.position.x, pose.position.y, pose.position.z};
    Joint_Pose_Euler_Result->publish(udp_joint_pose_euler_);

    arm_coordinate_.data = frame.force_sensor.coordinate;
    Arm_Coordinate_Result->publish(arm_coordinate_);
    if (force_sensor_version == 2) {
        const auto &force = frame.force_sensor.force;
        udp_sixforce_.force_fx = force[0];
        udp_sixforce_.force_fy = force[1];
        udp_sixforce_.force_fz = force[2];
        udp_sixforce_.force_mx = force[3];
        udp_sixforce_.force_my = force[4];
        udp_sixforce_.force_mz = force[5];
        Six_Force_Result->publish(udp_sixforce_);
        const auto &zero = frame.force_sensor.zero_force;
        udp_zeroforce_.force_fx = zero[0];
        udp_zeroforce_.force_fy = zero[1];
        udp_zeroforce_.force_fz = zero[2];
        udp_zeroforce_.force_mx = zero[3];
        udp_zeroforce_.force_my = zero[4];
        udp_zeroforce_.force_mz = zero[5];
        Six_Zero_Force_Result->publish(udp_zeroforce_);
    }
    if (force_sensor_version == 3) {
        udp_oneforce_.force_fz = frame.force_sensor.force[0];
        One_Force_Result->publish(udp_oneforce_);
        udp_onezeroforce_.force_fz = frame.force_sensor.zero_force[0];
        One_Zero_Force_Result->publish(udp_onezeroforce_);
    }
    if (options.hand_state == 1) {
        const auto &hand = frame.handState;
        std::copy(std::begin(hand.hand_angle), std::end(hand.hand_angle), udp_hand_status_.hand_angle.begin());
        std::copy(std::begin(hand.hand_force), std::end(hand.hand_force), udp_hand_status_.hand_force.begin());
        std::copy(std::begin(hand.hand_pos), std::end(hand.hand_pos), udp_hand_status_.hand_pos.begin());
        std::copy(std::begin(hand.hand_state), std::end(hand.hand_state), udp_hand_status_.hand_state.begin());
        udp_hand_status_.hand_err = hand.hand_err;
        Hand_Status_Result->publish(udp_hand_status_);
    }
    if (options.plus_base == 1) {
        Rm_Plus_Base_Result->publish(rm_driver::plus_base_message(frame.plus_base_info));
    }
    if (options.plus_state == 1) {
        Rm_Plus_State_Result->publish(rm_driver::plus_state_message(frame.plus_state_info));
    }
    if (options.lift_state == 1) {
        const auto &lift = frame.liftState;
        udp_lift_data_.height = lift.height;
        udp_lift_data_.pos = lift.pos;
        udp_lift_data_.current = lift.current;
        udp_lift_data_.err_flag = lift.err_flag;
        udp_lift_data_.en_flag = lift.en_flag;
        Lift_State_Result->publish(udp_lift_data_);
    }
    if (options.expand_state == 1) {
        const auto &expand = frame.expandState;
        udp_expand_data_.pos = expand.pos;
        udp_expand_data_.current = expand.current;
        udp_expand_data_.err_flag = expand.err_flag;
        udp_expand_data_.en_flag = expand.en_flag;
        udp_expand_data_.joint_id = expand.joint_id;
        udp_expand_data_.mode = expand.mode;
        Expand_State_Result->publish(udp_expand_data_);
    }
    if (options.arm_current_status == 1) {
        udp_arm_current_status_.arm_current_status = frame.arm_current_status;
        Arm_Current_Status_Result->publish(udp_arm_current_status_);
    }
    if (options.aloha_state == 1) {
        udp_aloha_data_.io1_state = frame.aloha_state.io1_state;
        udp_aloha_data_.io2_state = frame.aloha_state.io2_state;
        Aloha_State_Result->publish(udp_aloha_data_);
    }
}

void UdpPublisherNode::heart_timer_callback()
{
    int run_mode;
    const int ret = Rm_Api.rm_get_arm_run_mode(robot_handle, &run_mode);
    if (ret == 0) {
        consecutive_heartbeat_failures_ = 0;
        return;
    }
    if (++consecutive_heartbeat_failures_ >= 11) {
        RCLCPP_WARN(this->get_logger(), "Lost controller connection (%d), reconnecting", ret);
        udp_feedback.deactivate();
        on_disconnect_();
    }
}

bool UdpPublisherNode::read_data()
{
    memset(udp_socket_buffer, 0, sizeof(udp_socket_buffer));

    ssize_t numBytes = recvfrom(16, udp_socket_buffer, sizeof(udp_socket_buffer), 0,
        (struct sockaddr*) & clientAddr, &clientAddrLen);
    if (numBytes < 0) {
        // std::cerr << "Error in recvfrom" << std::endl;
        close(16);
        return false;
    }
    // 将接收到的数据输出到控制台
    udp_socket_buffer[numBytes] = '\0'; // 添加字符串结束符
    std::cout << "Received from "                                         //<< inet_ntoa(clientAddr.sin_addr)
    << ":" << ntohs(clientAddr.sin_port) << ": "
    << udp_socket_buffer << std::endl;
    if((udp_socket_buffer[numBytes-2]==0X0D)&&(udp_socket_buffer[numBytes-1]==0X0A))
    {
        return true;
    }
    else
    {
        // ROS_ERROR("udp_socket_buffer IS error");
        return false;
    }
}

UdpPublisherNode::UdpPublisherNode(rm_robot_handle *handle, const std::string &arm_ip,
                                   std::function<void()> on_disconnect):
    rclcpp::Node("udp_publish_node"), robot_handle(handle), on_disconnect_(std::move(on_disconnect)){
        /*************************************************多线程********************************************/
        callback_group_time1_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        callback_group_time2_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        callback_group_time3_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        /*****************************************************UDP定时器*****************************************************************/
        Udp_Timer = this->create_wall_timer(5ms, 
        std::bind(&UdpPublisherNode::udp_timer_callback,this), callback_group_time1_);
        /*****************************************************定时器*****************************************************************/
        Heart_Timer = this->create_wall_timer(std::chrono::milliseconds(500), 
        std::bind(&UdpPublisherNode::heart_timer_callback,this), callback_group_time2_);
        /********************************************************************UDP传输数据**********************************************************/
        Joint_Position_Result = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);                                    //发布当前的关节角度
        Udp_Feedback_Valid_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/udp_feedback_valid", 10);                         //发布真实UDP反馈有效性
        Arm_Position_Result = this->create_publisher<geometry_msgs::msg::Pose>("rm_driver/udp_arm_position", 10);                            //发布当前的关节姿态
        Six_Force_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/udp_six_force", 10);                          //发布当前的原始六维力数据
        Six_Zero_Force_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/udp_six_zero_force", 10);                //发布当前标坐标系下六维力数据
        One_Force_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/udp_one_force", 10);                          //发布当前的原始一维力数据
        One_Zero_Force_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/udp_one_zero_force", 10);                //发布当前目标坐标系下一维力数据
        Joint_Error_Code_Result = this->create_publisher<rm_ros_interfaces::msg::Jointerrorcode>("rm_driver/udp_joint_error_code", 10);      //发布当前的关节错误码
        // Sys_Err_Result = this->create_publisher<std_msgs::msg::UInt16>("rm_driver/udp_sys_err", 10);                                      //发布当前的系统错误码
        Rm_Err_Result = this->create_publisher<rm_ros_interfaces::msg::Rmerr>("rm_driver/udp_rm_err", 10);                                   //发布当前的机械臂错误码
        Arm_Coordinate_Result = this->create_publisher<std_msgs::msg::UInt16>("rm_driver/udp_arm_coordinate", 10);                           //发布当前六维力数据的基准坐标系
        Hand_Status_Result = this->create_publisher<rm_ros_interfaces::msg::Handstatus>("rm_driver/udp_hand_status", 10);                    //发布灵巧手状态数据

        Arm_Current_Status_Result = this->create_publisher<rm_ros_interfaces::msg::Armcurrentstatus>("rm_driver/udp_arm_current_status", 10);
        Joint_Current_Result = this->create_publisher<rm_ros_interfaces::msg::Jointcurrent>("rm_driver/udp_joint_current",10);
        Joint_En_Flag_Result = this->create_publisher<rm_ros_interfaces::msg::Jointenflag>("rm_driver/udp_joint_en_flag",10);
        Joint_Pose_Euler_Result = this->create_publisher<rm_ros_interfaces::msg::Jointposeeuler>("rm_driver/udp_joint_pose_euler",10);
        Joint_Speed_Result = this->create_publisher<rm_ros_interfaces::msg::Jointspeed>("rm_driver/udp_joint_speed",10);
        Joint_Temperature_Result = this->create_publisher<rm_ros_interfaces::msg::Jointtemperature>("rm_driver/udp_joint_temperature",10);
        Joint_Voltage_Result = this->create_publisher<rm_ros_interfaces::msg::Jointvoltage>("rm_driver/udp_joint_voltage",10);
        Rm_Plus_Base_Result = this->create_publisher<rm_ros_interfaces::msg::Rmplusbase>("rm_driver/udp_rm_plus_base",10);
        Rm_Plus_State_Result = this->create_publisher<rm_ros_interfaces::msg::Rmplusstate>("rm_driver/udp_rm_plus_state",10);
        Lift_State_Result = this->create_publisher<rm_ros_interfaces::msg::Udpliftstate>("rm_driver/udp_lift_state",10);
        Expand_State_Result = this->create_publisher<rm_ros_interfaces::msg::Udpexpandstate>("rm_driver/udp_expand_state",10);
        Aloha_State_Result = this->create_publisher<rm_ros_interfaces::msg::Alohastate>("rm_driver/udp_aloha_state",10);
        auto clock = get_clock();
        udp_feedback.activate(arm_ip, [clock]() { return clock->now().nanoseconds(); });
    }


UdpPublisherNode::~UdpPublisherNode()
{
    udp_feedback.deactivate();
}

RmArm::RmArm():
    rclcpp::Node("rm_driver"){
    //参数初始化
    this->declare_parameter("arm_ip", arm_ip_);
    arm_ip_ = this->get_parameter("arm_ip").as_string();
    
    this->declare_parameter("udp_ip", "192.168.1.10");
    udp_ip_ = this->get_parameter("udp_ip").as_string();
    rm_realtime_push_config_t initial_udp_config{};
    if (!rm_driver::set_udp_address(initial_udp_config, udp_ip_)) {
        throw std::invalid_argument("udp_ip must be an IPv4 address");
    }

    this->declare_parameter<std::string>("arm_type", arm_type_);
    this->get_parameter<std::string>("arm_type", arm_type_);

    this->declare_parameter<int>("tcp_port", tcp_port_);
    this->get_parameter<int>("tcp_port", tcp_port_);

    this->declare_parameter<int>("udp_port", udp_port_);
    this->get_parameter<int>("udp_port", udp_port_);

    this->declare_parameter<int>("arm_dof", arm_dof_);
    this->get_parameter<int>("arm_dof", arm_dof_);

    this->declare_parameter<int>("udp_cycle", udp_cycle_);
    this->get_parameter<int>("udp_cycle", udp_cycle_);

    this->declare_parameter<int>("udp_force_coordinate", udp_force_coordinate_);
    this->get_parameter<int>("udp_force_coordinate", udp_force_coordinate_);

    this->declare_parameter<bool>("udp_hand", udp_hand_);
    this->get_parameter<bool>("udp_hand", udp_hand_);

    this->declare_parameter<bool>("udp_plus_base", udp_rm_plus_base_);
    this->get_parameter<bool>("udp_plus_base", udp_rm_plus_base_);

    this->declare_parameter<bool>("udp_plus_state", udp_rm_plus_state_);
    this->get_parameter<bool>("udp_plus_state", udp_rm_plus_state_);

    this->declare_parameter<int>("trajectory_mode", trajectory_mode_);
    this->get_parameter<int>("trajectory_mode", trajectory_mode_);

    this->declare_parameter<bool>("udp_joint_speed_state", udp_joint_speed_state_);
    this->get_parameter<bool>("udp_joint_speed_state", udp_joint_speed_state_);

    this->declare_parameter<bool>("udp_lift_state", udp_lift_state_);
    this->get_parameter<bool>("udp_lift_state", udp_lift_state_);

    this->declare_parameter<bool>("udp_expand_state", udp_expand_state_);
    this->get_parameter<bool>("udp_expand_state", udp_expand_state_);

    this->declare_parameter<bool>("udp_arm_current_status", udp_arm_current_status_state_);
    this->get_parameter<bool>("udp_arm_current_status", udp_arm_current_status_state_);

    this->declare_parameter<bool>("udp_aloha_state", udp_aloha_state_);
    this->get_parameter<bool>("udp_aloha_state", udp_aloha_state_);

    this->declare_parameter<int>("radio", radio_);
    this->get_parameter<int>("radio", radio_);

    arm_joints = this->declare_parameter("arm_joints", arm_joints);
    if ((arm_dof_ != 6 && arm_dof_ != 7) ||
        arm_joints.size() < static_cast<std::size_t>(arm_dof_)) {
        throw std::invalid_argument("arm_dof must be 6 or 7 with a name for each joint");
    }
    
    if(arm_type_ == "RM_65")
    {
        // Rm_Api.Service_RM_API_Init(65, NULL);
        realman_arm = 65;
    }
    else if(arm_type_ == "RM_75")
    {
        // Rm_Api.Service_RM_API_Init(75, NULL);
        realman_arm = 75;
    }
    else if(arm_type_ == "RM_63")
    {
        // Rm_Api.Service_RM_API_Init(632, NULL);
        realman_arm = 63;
    }
    else if(arm_type_ == "RM_eco65")
    {
        // Rm_Api.Service_RM_API_Init(651, NULL);
        realman_arm = 651;
    }
    else if(arm_type_ == "RM_eco63")
    {
        // Rm_Api.Service_RM_API_Init(634, NULL);
        realman_arm = 634;
    }
    else if(arm_type_ == "RM_eco62")
    {
        // Rm_Api.Service_RM_API_Init(62, NULL);
        realman_arm = 62;
    }
    else if(arm_type_ == "GEN_72")
    {
        // Rm_Api.Service_RM_API_Init(72, NULL);
        realman_arm = 72;
    }
    else if(arm_type_ == "RX_75")
    {
        realman_arm = 75;
    }
    /************************************************初始化变量********************************************/
    udp_real_joint_.name.assign(arm_joints.begin(), arm_joints.begin() + arm_dof_);
    udp_real_joint_.position.resize(arm_dof_);
    udp_joint_error_code_.joint_error.resize(arm_dof_);
    Arm_original_state.joint.resize(arm_dof_);
    Arm_state.joint.resize(arm_dof_);
    udp_joint_current_.joint_current.resize(arm_dof_);
    udp_joint_en_flag_.joint_en_flag.resize(arm_dof_);
    udp_joint_speed_.joint_speed.resize(arm_dof_);
    udp_joint_temperature_.joint_temperature.resize(arm_dof_);
    udp_joint_voltage_.joint_voltage.resize(arm_dof_);
    arm_dof_g = arm_dof_;
    /**************************************************end**********************************************/
    
    /**********************************************初始化、连接函数****************************************/

    while (rclcpp::ok() && !(robot_handle = connection_.try_open(arm_ip_, tcp_port_))) {
        RCLCPP_WARN(this->get_logger(), "Waiting for an SDK connection to %s:%d",
                    arm_ip_.c_str(), tcp_port_);
        rclcpp::sleep_for(1s);
    }
    if (!rclcpp::ok()) {
        throw std::runtime_error("Controller connection interrupted");
    }
    RCLCPP_INFO(this->get_logger(), "Connected to %s:%d", arm_ip_.c_str(), tcp_port_);

    const char *startup_fence = std::getenv("RM_DRIVER_ENABLE_ELECTRONIC_FENCE_ON_STARTUP");
    if (startup_fence && std::strcmp(startup_fence, "true") == 0) {
        rm_driver::verify_fence_support(Rm_Api, robot_handle);
        rm_driver::enable_configured_box_fence(Rm_Api, robot_handle);
        RCLCPP_INFO(get_logger(), "Electronic fence enabled and verified (cuboid, whole arm inside)");
    }

    /***************************************************end**********************************************/

    /*************************************************多线程********************************************/
    callback_group_sub1_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt1 = rclcpp::SubscriptionOptions();
    sub_opt1.callback_group = callback_group_sub1_;
    callback_group_sub2_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt2 = rclcpp::SubscriptionOptions();
    sub_opt2.callback_group = callback_group_sub2_;
    callback_group_sub3_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt3 = rclcpp::SubscriptionOptions();
    sub_opt3.callback_group = callback_group_sub3_;
    callback_group_sub4_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt4 = rclcpp::SubscriptionOptions();
    sub_opt4.callback_group = callback_group_sub4_;
    callback_group_sub5_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt5 = rclcpp::SubscriptionOptions();
    sub_opt5.callback_group = callback_group_sub5_;

    Get_Arm_Version();//获取机械臂版本
    Get_Controller_Version();//获取控制器版本
    // RCLCPP_INFO (this->get_logger(),"11speed is %d\n",udp_joint_speed_state_);
    Set_UDP_Configuration(initial_udp_config);

    /******************************************************获取udp配置********************************************************************/
    Get_Realtime_Push_Result = this->create_publisher<rm_ros_interfaces::msg::Setrealtimepush>("rm_driver/get_realtime_push_result", rclcpp::ParametersQoS());
    Get_Realtime_Push_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_realtime_push_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Realtime_Push_Callback,this,std::placeholders::_1),
        sub_opt2);
    /******************************************************设置udp配置********************************************************************/
    Set_Realtime_Push_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_realtime_push_result", rclcpp::ParametersQoS());
    Set_Realtime_Push_Cmd = this->create_subscription<rm_ros_interfaces::msg::Setrealtimepush>("rm_driver/set_realtime_push_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Realtime_Push_Callback,this,std::placeholders::_1),
        sub_opt2);
/******************************************************************************end*******************************************************************/

/***********************************************************************运动配置**********************************************************************/
    /****************************************MoveJ运动控制*************************************/
    guarded_dispatch.connected();
    guard_connection_ = std::to_string(std::random_device{}()) + "-" + std::to_string(now().nanoseconds());
    guarded_service_ = create_service<GuardedMove>("rm_driver/guarded_movej_inside",
        std::bind(&RmArm::guarded_move, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, callback_group_sub4_);
    if (declare_parameter<bool>("enable_robot_control_services", false)) {
        emergency_stop_service_ = create_service<Trigger>("/robot_control/emergency_stop",
            [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
                const int rc = stop_motion();
                res->success = rc == 0;
                res->message = res->success ? "Trajectory stopped" : "Stop failed, SDK " + std::to_string(rc);
            });
        return_home_service_ = create_service<Trigger>("/robot_control/return_home",
            std::bind(&RmArm::return_home, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, callback_group_sub4_);
        set_initial_pose_service_ = create_service<Trigger>("/robot_control/set_initial_pose",
            std::bind(&RmArm::set_initial_pose, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, callback_group_sub4_);
    }
    MoveJ_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/movej_result", rclcpp::ParametersQoS());
    MoveJ_Cmd = this->create_subscription<rm_ros_interfaces::msg::Movej>("rm_driver/movej_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_MoveJ_Callback,this,std::placeholders::_1),
        sub_opt4);
    /****************************************MoveL运动控制*************************************/
    MoveL_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/movel_result", rclcpp::ParametersQoS());
    MoveL_Cmd = this->create_subscription<rm_ros_interfaces::msg::Movel>("rm_driver/movel_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_MoveL_Callback,this,std::placeholders::_1),
        sub_opt4);
    MoveL_offset_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/movel_offset_result", rclcpp::ParametersQoS());
    MoveL_offset_Cmd = this->create_subscription<rm_ros_interfaces::msg::Moveloffset>("rm_driver/movel_offset_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_MoveL_Offset_Callback,this,std::placeholders::_1),
        sub_opt4);
    /****************************************MoveC运动控制*************************************/
    MoveC_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/movec_result", rclcpp::ParametersQoS());
    MoveC_Cmd = this->create_subscription<rm_ros_interfaces::msg::Movec>("rm_driver/movec_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_MoveC_Callback,this,std::placeholders::_1),
        sub_opt4);
    /******************************************角度透传*****************************************/
    Movej_CANFD_Cmd = this->create_subscription<rm_ros_interfaces::msg::Jointpos>("rm_driver/movej_canfd_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Movej_CANFD_Callback,this,std::placeholders::_1),
        sub_opt4);
    Movej_CANFD_Custom_Cmd = this->create_subscription<rm_ros_interfaces::msg::Jointposcustom>("rm_driver/movej_canfd_custom_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Movej_CANFD_Custom_Callback,this,std::placeholders::_1),
        sub_opt4);
    /*******************************************位姿透传****************************************/
    Movep_CANFD_Cmd = this->create_subscription<rm_ros_interfaces::msg::Cartepos>("rm_driver/movep_canfd_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Movep_CANFD_Callback,this,std::placeholders::_1),
        sub_opt4);
    Movep_CANFD_Custom_Cmd = this->create_subscription<rm_ros_interfaces::msg::Carteposcustom>("rm_driver/movep_canfd_custom_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Movep_CANFD_Custom_Callback,this,std::placeholders::_1),
        sub_opt4);
    /****************************************MoveJ_P运动控制*************************************/
    MoveJ_P_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/movej_p_result", rclcpp::ParametersQoS());
    MoveJ_P_Cmd = this->create_subscription<rm_ros_interfaces::msg::Movejp>("rm_driver/movej_p_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_MoveJ_P_Callback,this,std::placeholders::_1),
        sub_opt4);
    /***********************************************轨迹急停****************************************/
    Move_Stop_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/move_stop_result", rclcpp::ParametersQoS());
    Move_Stop_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/move_stop_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Move_Stop_Callback,this,std::placeholders::_1),
        sub_opt2);

    Arm_Emergency_Stop_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/emergency_stop_result", rclcpp::ParametersQoS());
    Arm_Emergency_Stop_Cmd = this->create_subscription<rm_ros_interfaces::msg::Stop>("rm_driver/emergency_stop_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Emergency_Stop_Callback,this,std::placeholders::_1),
        sub_opt2);
    /***********************************************轨迹暂停****************************************/
    Arm_Pause_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/pause_result", rclcpp::ParametersQoS());
    Arm_Pause_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/pause_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Pause_Callback,this,std::placeholders::_1),
        sub_opt2);
    /***********************************************轨迹暂停后继续轨迹运动****************************************/
    Set_Arm_Continue_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_arm_continue_result", rclcpp::ParametersQoS());
    Set_Arm_Continue_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/set_arm_continue_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Arm_Continue_Callback,this,std::placeholders::_1),
        sub_opt2);

/******************************************************************************end*******************************************************************/

/******************************************************************************示教指令*****************************************************************/
    /*********************************************************关节示教*****************************************************************/
    Set_Joint_Teach_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_joint_teach_result", rclcpp::ParametersQoS());
    Set_Joint_Teach_Cmd = this->create_subscription<rm_ros_interfaces::msg::Jointteach>("rm_driver/set_joint_teach_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Joint_Teach_Callback,this,std::placeholders::_1),
        sub_opt4);
    /*********************************************************位置示教*****************************************************************/
    Set_Pos_Teach_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_pos_teach_result", rclcpp::ParametersQoS());
    Set_Pos_Teach_Cmd = this->create_subscription<rm_ros_interfaces::msg::Posteach>("rm_driver/set_pos_teach_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Pos_Teach_Callback,this,std::placeholders::_1),
        sub_opt4);
    /*********************************************************姿态示教*****************************************************************/
    Set_Ort_Teach_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_ort_teach_result", rclcpp::ParametersQoS());
    Set_Ort_Teach_Cmd = this->create_subscription<rm_ros_interfaces::msg::Ortteach>("rm_driver/set_ort_teach_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Ort_Teach_Callback,this,std::placeholders::_1),
        sub_opt4);
    /*********************************************************示教停止*****************************************************************/
    Set_Stop_Teach_Cmd_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_stop_teach_result", rclcpp::ParametersQoS());
    Set_Stop_Teach_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/set_stop_teach_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Stop_Teach_Callback,this,std::placeholders::_1),
        sub_opt2);
/******************************************************************************end*****************************************************************/

/******************************************************************************四代控制器新增*****************************************************************/
    /************************************************************************查询机械臂基本信息***************************************************************/
    // if(controller_version==4){
    //     Get_Arm_Software_Version_Result_v4 = this->create_publisher<rm_ros_interfaces::msg::Armsoftversionv4>("rm_driver/get_arm_software_version_result", rclcpp::ParametersQoS());
    //     Get_Arm_Software_Version_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_arm_software_version_cmd",rclcpp::ParametersQoS(),
    //         std::bind(&RmArm::Arm_Get_Arm_Software_Info_Callback,this,std::placeholders::_1),
    //         sub_opt2);}
    // if(controller_version==3){
    //     Get_Arm_Software_Version_Result_v3 = this->create_publisher<rm_ros_interfaces::msg::Armsoftversionv3>("rm_driver/get_arm_software_version_result", rclcpp::ParametersQoS());
    //     Get_Arm_Software_Version_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_arm_software_version_cmd",rclcpp::ParametersQoS(),
    //         std::bind(&RmArm::Arm_Get_Arm_Software_Info_Callback,this,std::placeholders::_1),
    //         sub_opt2);}
    Get_Arm_Software_Version_Result = this->create_publisher<rm_ros_interfaces::msg::Armsoftversion>("rm_driver/get_arm_software_version_result", rclcpp::ParametersQoS());
    Get_Arm_Software_Version_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_arm_software_version_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Arm_Software_Info_Callback,this,std::placeholders::_1),
        sub_opt2);
    /************************************************************************查询软件版本***************************************************************/
    Get_Robot_Info_Result = this->create_publisher<rm_ros_interfaces::msg::RobotInfo>("rm_driver/get_robot_info_result", rclcpp::ParametersQoS());
    Get_Robot_Info_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_robot_info_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Robot_Info_Callback,this,std::placeholders::_1),
        sub_opt2);
    /************************************************************************查询关节软件版本***************************************************************/
    Get_Joint_Software_Version_Result = this->create_publisher<rm_ros_interfaces::msg::Jointversion>("rm_driver/get_joint_software_version_result", rclcpp::ParametersQoS());
    Get_Joint_Software_Version_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_joint_software_version_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Joint_Software_Version_Callback,this,std::placeholders::_1),
        sub_opt2);
    /************************************************************************查询末端接口板软件版本号***************************************************************/
    Get_Tool_Software_Version_Result = this->create_publisher<rm_ros_interfaces::msg::Toolsoftwareversionv4>("rm_driver/get_tool_software_version_result", rclcpp::ParametersQoS());
    Get_Tool_Software_Version_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_tool_software_version_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Tool_Software_Version_Callback,this,std::placeholders::_1),
        sub_opt2);
    /************************************************************************ 查询流程图运行状态***************************************************************/
    Get_Flowchart_Program_Run_State_Result = this->create_publisher<rm_ros_interfaces::msg::Flowchartrunstate>("rm_driver/get_flowchart_program_run_state_result", rclcpp::ParametersQoS());
    Get_Flowchart_Program_Run_State_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_flowchart_program_run_state_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Flowchart_Program_Run_State_Callback,this,std::placeholders::_1),
        sub_opt2);
    
    /************************************************************************轨迹列表相关***************************************************************/
    Get_Trajectory_File_List_Result = this->create_publisher<rm_ros_interfaces::msg::Trajectorylist>("rm_driver/get_trajectory_file_list_result", rclcpp::ParametersQoS());
    Get_Trajectory_File_List_Cmd = this->create_subscription<rm_ros_interfaces::msg::Gettrajectorylist>("rm_driver/get_trajectory_file_list_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Get_Trajectory_File_List_Callback,this,std::placeholders::_1),
        sub_opt2);
    Set_Run_Trajectory_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_run_trajectory_result", rclcpp::ParametersQoS());
    Set_Run_Trajectory_Cmd = this->create_subscription<std_msgs::msg::String>("rm_driver/set_run_trajectory_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Run_Trajectory_Callback,this,std::placeholders::_1),
        sub_opt2);
    Delete_Trajectory_File_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/delete_trajectory_file_result", rclcpp::ParametersQoS());
    Delete_Trajectory_File_Cmd = this->create_subscription<std_msgs::msg::String>("rm_driver/delete_trajectory_file_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Delete_Trajectory_File_Callback,this,std::placeholders::_1),
        sub_opt2);
    Save_Trajectory_File_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/save_trajectory_file_result", rclcpp::ParametersQoS());
    Save_Trajectory_File_Cmd = this->create_subscription<std_msgs::msg::String>("rm_driver/save_trajectory_file_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Save_Trajectory_File_Callback,this,std::placeholders::_1),
        sub_opt2);
    
    /************************************************************************Modbus相关(四代控制器)***************************************************************/
    /***********************************************************************设置控制器RS485模式(三四代共用)***********************************************************************/
    Set_Controller_RS485_Mode_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_controller_rs485_mode_result", rclcpp::ParametersQoS());
    Set_Controller_RS485_Mode_Cmd = this->create_subscription<rm_ros_interfaces::msg::RS485params>("rm_driver/set_controller_rs485_mode_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Controller_RS485_Mode_Callback,this,std::placeholders::_1),
        sub_opt5);
    // Add_Modbus_Tcp_Master_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/add_modbus_tcp_master_result", rclcpp::ParametersQoS());
    // Add_Modbus_Tcp_Master_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpmasterinfo>("rm_driver/add_modbus_tcp_master_cmd",rclcpp::ParametersQoS(),
    //     std::bind(&RmArm::Add_Modbus_Tcp_Master_Callback,this,std::placeholders::_1),
    //     sub_opt5);
    // Delete_Modbus_Tcp_Master_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/delete_modbus_tcp_master_result", rclcpp::ParametersQoS());
    // Delete_Modbus_Tcp_Master_Cmd = this->create_subscription<rm_ros_interfaces::msg::Mastername>("rm_driver/delete_modbus_tcp_master_cmd",rclcpp::ParametersQoS(),
    //     std::bind(&RmArm::Delete_Modbus_Tcp_Master_Callback,this,std::placeholders::_1),
    //     sub_opt5);
    /************************************************************************Modbus相关(四代控制器)***************************************************************/
    /************************************************************************新增Modbus TCP主站***************************************************************/
    if(controller_type == 4)
    {
        Add_Modbus_Tcp_Master_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/add_modbus_tcp_master_result", rclcpp::ParametersQoS());
        Add_Modbus_Tcp_Master_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpmasterinfo>("rm_driver/add_modbus_tcp_master_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Add_Modbus_Tcp_Master_Callback,this,std::placeholders::_1),
            sub_opt5);
        /************************************************************************更新Modbus TCP主站***************************************************************/
        Update_Modbus_Tcp_Master_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/update_modbus_tcp_master_result", rclcpp::ParametersQoS());
        Update_Modbus_Tcp_Master_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpmasterupdata>("rm_driver/update_modbus_tcp_master_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Update_Modbus_Tcp_Master_Callback,this,std::placeholders::_1),
            sub_opt5);
        /************************************************************************删除Modbus TCP主站***************************************************************/
        Delete_Modbus_Tcp_Master_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/delete_modbus_tcp_master_result", rclcpp::ParametersQoS());
        Delete_Modbus_Tcp_Master_Cmd = this->create_subscription<rm_ros_interfaces::msg::Mastername>("rm_driver/delete_modbus_tcp_master_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Delete_Modbus_Tcp_Master_Callback,this,std::placeholders::_1),
            sub_opt5);
        /************************************************************************查询指定modbus主站*****************************************************************/
        Get_Modbus_Tcp_Master_Result = this->create_publisher<rm_ros_interfaces::msg::Modbustcpmasterinfo>("rm_driver/get_modbus_tcp_master_result", rclcpp::ParametersQoS());
        Get_Modbus_Tcp_Master_Cmd = this->create_subscription<rm_ros_interfaces::msg::Mastername>("rm_driver/get_modbus_tcp_master_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Get_Modbus_Tcp_Master_Callback,this,std::placeholders::_1),
            sub_opt5);
        /***********************************************************************查询modbus主站列表***********************************************************************/
        Get_Modbus_Tcp_Master_List_Result = this->create_publisher<rm_ros_interfaces::msg::Modbustcpmasterlist>("rm_driver/get_modbus_tcp_master_list_result", rclcpp::ParametersQoS());
        Get_Modbus_Tcp_Master_List_Cmd = this->create_subscription<rm_ros_interfaces::msg::Getmodbustcpmasterlist>("rm_driver/get_modbus_tcp_master_list_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Get_Modbus_Tcp_Master_List_Callback,this,std::placeholders::_1),
            sub_opt5);
        
        /***********************************************************************查询控制器RS485模式(四代控制器支持)***********************************************************************/
        Get_Controller_RS485_Mode_v4_Result = this->create_publisher<rm_ros_interfaces::msg::RS485params>("rm_driver/get_controller_rs485_mode_result", rclcpp::ParametersQoS());
        Get_Controller_RS485_Mode_v4_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_controller_rs485_mode_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Get_Controller_RS485_Mode_v4_Callback,this,std::placeholders::_1),
            sub_opt5);
        /***********************************************************************设置工具端RS485模式(四代控制器支持)***********************************************************************/
        Set_Tool_RS485_Mode_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_tool_rs485_mode_result", rclcpp::ParametersQoS());
        Set_Tool_RS485_Mode_Cmd = this->create_subscription<rm_ros_interfaces::msg::RS485params>("rm_driver/set_tool_rs485_mode_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Set_Tool_RS485_Mode_Callback,this,std::placeholders::_1),
            sub_opt5);
        /***********************************************************************查询工具端RS485模式(四代控制器支持)***********************************************************************/
        Get_Tool_RS485_Mode_v4_Result = this->create_publisher<rm_ros_interfaces::msg::RS485params>("rm_driver/get_tool_rs485_mode_v4_result", rclcpp::ParametersQoS());
        Get_Tool_RS485_Mode_v4_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_tool_rs485_mode_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Get_Tool_RS485_Mode_v4_Callback,this,std::placeholders::_1),
            sub_opt2);
    }
    else{
        // Set_Controller_RS485_Mode_Cmd = this->create_subscription<rm_ros_interfaces::msg::RS485params>("rm_driver/set_controller_rs485_mode_cmd",rclcpp::ParametersQoS(),
        //     std::bind(&RmArm::Set_Controller_RS485_Mode_Callback,this,std::placeholders::_1),
        //     sub_opt5);
        Close_Controller_RS485_Modbus_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/close_controller_rtu_modbus_result", rclcpp::ParametersQoS());
        Close_Controller_RS485_Modbus_Cmd = this->create_subscription<std_msgs::msg::UInt16>("rm_driver/close_controller_rtu_modbus_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Close_Controller_RS485_Modbus_Callback,this,std::placeholders::_1),
            sub_opt5);
        Set_Controller_Tcp_Modbus_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_controller_tcp_mode_result", rclcpp::ParametersQoS());
        Set_Controller_Tcp_Modbus_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpmasterinfo>("rm_driver/set_controller_tcp_mode_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Set_Controller_Tcp_Mode_Callback,this,std::placeholders::_1),
        sub_opt5);
        Close_Controller_Tcp_Modbus_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/close_controller_tcp_modbus_result", rclcpp::ParametersQoS());
        Close_Controller_Tcp_Modbus_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/close_controller_tcp_modbus_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Close_Controller_Tcp_Modbus_Callback,this,std::placeholders::_1),
            sub_opt5);
    }

        /***********************************************************************Modbus RTU协议读线圈***********************************************************************/
        Read_Modbus_RTU_Coils_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_rtu_coils_result", rclcpp::ParametersQoS());
        Read_Modbus_RTU_Coils_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>("rm_driver/read_modbus_rtu_coils_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_RTU_Coils_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus RTU协议写线圈***********************************************************************/
        Write_Modbus_RTU_Coils_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/write_modbus_rtu_coils_result", rclcpp::ParametersQoS());
        Write_Modbus_RTU_Coils_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbusrtuwriteparams>("rm_driver/write_modbus_rtu_coils_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Write_Modbus_RTU_Coils_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus RTU协议读离散量输入***********************************************************************/
        Read_Modbus_RTU_Input_Status_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_rtu_input_status_result", rclcpp::ParametersQoS());
        Read_Modbus_RTU_Input_Status_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>("rm_driver/read_modbus_rtu_input_status_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_RTU_Input_Status_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus RTU协议读保持寄存器***********************************************************************/
        Read_Modbus_RTU_Holding_Registers_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_rtu_holding_registers_result", rclcpp::ParametersQoS());
        Read_Modbus_RTU_Holding_Registers_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>("rm_driver/read_modbus_rtu_holding_registers_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_RTU_Holding_Registers_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus RTU协议写保持寄存器***********************************************************************/
        Write_Modbus_RTU_Registers_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/write_modbus_rtu_registers_result", rclcpp::ParametersQoS());
        Write_Modbus_RTU_Registers_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbusrtuwriteparams>("rm_driver/write_modbus_rtu_registers_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Write_Modbus_RTU_Registers_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus RTU协议读输入寄存器***********************************************************************/
        Read_Modbus_RTU_Input_Registers_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_rtu_input_registers_result", rclcpp::ParametersQoS());
        Read_Modbus_RTU_Input_Registers_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>("rm_driver/read_modbus_rtu_input_registers_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_RTU_Input_Registers_Callback,this,std::placeholders::_1),
            sub_opt2);
        

        /***********************************************************************Modbus TCP协议读线圈***********************************************************************/
        Read_Modbus_TCP_Coils_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_tcp_coils_result", rclcpp::ParametersQoS());
        Read_Modbus_TCP_Coils_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpreadparams>("rm_driver/read_modbus_tcp_coils_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_TCP_Coils_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus TCP协议写线圈***********************************************************************/
        Write_Modbus_TCP_Coils_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/write_modbus_tcp_coils_result", rclcpp::ParametersQoS());
        Write_Modbus_TCP_Coils_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpwriteparams>("rm_driver/write_modbus_tcp_coils_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Write_Modbus_TCP_Coils_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus TCP协议读离散量输入***********************************************************************/
        Read_Modbus_TCP_Input_Status_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_tcp_input_status_result", rclcpp::ParametersQoS());
        Read_Modbus_TCP_Input_Status_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpreadparams>("rm_driver/read_modbus_tcp_input_status_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_TCP_Input_Status_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus TCP协议读保持寄存器***********************************************************************/
        Read_Modbus_TCP_Holding_Registers_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_tcp_holding_registers_result", rclcpp::ParametersQoS());
        Read_Modbus_TCP_Holding_Registers_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpreadparams>("rm_driver/read_modbus_tcp_holding_registers_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_TCP_Holding_Registers_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus TCP协议写保持寄存器***********************************************************************/
        Write_Modbus_TCP_Registers_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/write_modbus_tcp_registers_result", rclcpp::ParametersQoS());
        Write_Modbus_TCP_Registers_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpwriteparams>("rm_driver/write_modbus_tcp_registers_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Write_Modbus_TCP_Registers_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************Modbus TCP协议读输入寄存器***********************************************************************/
        Read_Modbus_TCP_Input_Registers_Result = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>("rm_driver/read_modbus_tcp_input_registers_result", rclcpp::ParametersQoS());
        Read_Modbus_TCP_Input_Registers_Cmd = this->create_subscription<rm_ros_interfaces::msg::Modbustcpreadparams>("rm_driver/read_modbus_tcp_input_registers_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Read_Modbus_TCP_Input_Registers_Callback,this,std::placeholders::_1),
            sub_opt2);
        
        /***********************************************************************文件下发***********************************************************************/
        Send_Project_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/send_project_result", rclcpp::ParametersQoS());
        Send_Project_Cmd = this->create_subscription<rm_ros_interfaces::msg::Sendproject>("rm_driver/send_project_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Send_Project_Callback,this,std::placeholders::_1),
            sub_opt2);
        /***********************************************************************查询在线编程运行状态***********************************************************************/
        Get_Program_Run_State_Result = this->create_publisher<rm_ros_interfaces::msg::Programrunstate>("rm_driver/get_program_run_state_result", rclcpp::ParametersQoS());
        Get_Program_Run_State_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_program_run_state_cmd",rclcpp::ParametersQoS(),
            std::bind(&RmArm::Get_Program_Run_State_Callback,this,std::placeholders::_1),
            sub_opt2);

/******************************************************************************end*****************************************************************/

/**********************************************************************透传力位混合控制***********************************************************/
    /******************************************************开启力位混合********************************************************************/
    Start_Force_Position_Move_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/start_force_position_move_result", rclcpp::ParametersQoS());
    Start_Force_Position_Move_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/start_force_position_move_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Start_Force_Position_Move_Callback,this,std::placeholders::_1),
        sub_opt2);
    /********************************************************关闭力位混合*******************************************************************/
    Stop_Force_Position_Move_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/stop_force_position_move_result", rclcpp::ParametersQoS());
    Stop_Force_Position_Move_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/stop_force_position_move_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Stop_Force_Position_Move_Callback,this,std::placeholders::_1),
        sub_opt2);
    /********************************************************角度透传力位混合*****************************************************************/
    Force_Position_Move_Joint_Cmd = this->create_subscription<rm_ros_interfaces::msg::Forcepositionmovejoint>("rm_driver/force_position_move_joint_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Force_Position_Move_Joint_Callback,this,std::placeholders::_1),
        sub_opt4);
    /********************************************************位姿透传力位混合*****************************************************************/
    Force_Position_Move_Pose_Cmd = this->create_subscription<rm_ros_interfaces::msg::Forcepositionmovepose>("rm_driver/force_position_move_pose_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Force_Position_Move_Pose_Callback,this,std::placeholders::_1),
        sub_opt4);
    /********************************************************位姿透传力位补偿*****************************************************************/
    Force_Position_Move_Cmd = this->create_subscription<rm_ros_interfaces::msg::Forcepositionmove>("rm_driver/force_position_move_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Force_Position_Move_Callback,this,std::placeholders::_1),
        sub_opt4);
    /********************************************************设置力位混合控制*******************************************************************/
    Set_Force_Postion_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_force_postion_result", rclcpp::ParametersQoS());
    Set_Force_Postion_Cmd = this->create_subscription<rm_ros_interfaces::msg::Setforceposition>("rm_driver/set_force_postion_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Force_Postion_Callback,this,std::placeholders::_1),
        sub_opt4);
    /********************************************************结束力位混合控制*******************************************************************/
    Stop_Force_Postion_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/stop_force_postion_result", rclcpp::ParametersQoS());
    Stop_Force_Postion_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/stop_force_postion_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Stop_Force_Postion_Callback,this,std::placeholders::_1),
        sub_opt4);
/****************************************************************************end******************************************************************/

/************************************************************************坐标系指令*************************************************************/
    /**********************************************************切换工作坐标系********************************************************************/
    Change_Work_Frame_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/change_work_frame_result", rclcpp::ParametersQoS());
    Change_Work_Frame_Cmd = this->create_subscription<std_msgs::msg::String>("rm_driver/change_work_frame_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Change_Work_Frame_Callback,this,std::placeholders::_1),
        sub_opt2);

    /**********************************************************切换工具坐标系********************************************************************/
    Change_Tool_Frame_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/change_tool_frame_result", rclcpp::ParametersQoS());
    Change_Tool_Frame_Cmd = this->create_subscription<std_msgs::msg::String>("rm_driver/change_tool_frame_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Change_Tool_Frame_Callback,this,std::placeholders::_1),
        sub_opt2);
        
    /**********************************************************获得工作坐标系********************************************************************/
    Get_Curr_WorkFrame_Result = this->create_publisher<std_msgs::msg::String>("rm_driver/get_curr_workFrame_result", rclcpp::ParametersQoS());
    Get_Curr_WorkFrame_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_curr_workFrame_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Curr_WorkFrame_Callback,this,std::placeholders::_1),
        sub_opt2);
    /**********************************************************获得工具坐标系********************************************************************/
    Get_Current_Tool_Frame_Result = this->create_publisher<std_msgs::msg::String>("rm_driver/get_current_tool_frame_result", rclcpp::ParametersQoS());
    Get_Current_Tool_Frame_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_current_tool_frame_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Current_Tool_Frame_Callback,this,std::placeholders::_1),
        sub_opt2);
    /**********************************************************获得所有工具坐标系********************************************************************/
    Get_All_Tool_Frame_Result = this->create_publisher<rm_ros_interfaces::msg::Getallframe>("rm_driver/get_all_tool_frame_result", rclcpp::ParametersQoS());
    Get_All_Tool_Frame_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_all_tool_frame_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_All_Tool_Frame_Callback,this,std::placeholders::_1),
        sub_opt2);
    /**********************************************************获得所有工作坐标系********************************************************************/
    Get_All_Work_Frame_Result = this->create_publisher<rm_ros_interfaces::msg::Getallframe>("rm_driver/get_all_work_frame_result", rclcpp::ParametersQoS());
    Get_All_Work_Frame_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_all_work_frame_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_All_Work_Frame_Callback,this,std::placeholders::_1),
        sub_opt2);
/*****************************************************************************end***************************************************************/
    
    /**********************************************************设置工具端电源输出********************************************************************/
    Set_Tool_Voltage_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_tool_voltage_result", rclcpp::ParametersQoS());
    Set_Tool_Voltage_Cmd = this->create_subscription<std_msgs::msg::UInt16>("rm_driver/set_tool_voltage_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Tool_Voltage_Callback,this,std::placeholders::_1),
        sub_opt2);
    /*****************************************************************************end***************************************************************/

    /**********************************************************清除机械臂错误码********************************************************************/
    Set_Joint_Err_Clear_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_joint_err_clear_result", rclcpp::ParametersQoS());
    Set_Joint_Err_Clear_Cmd = this->create_subscription<rm_ros_interfaces::msg::Jointerrclear>("rm_driver/set_joint_err_clear_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Joint_Err_Clear_Callback,this,std::placeholders::_1),
        sub_opt2);
    /*****************************************************************************end***************************************************************/

/********************************************************************末端工具-手爪控制****************************************************************/
    /****************************************手爪持续力控夹取**********************************/
    Set_Gripper_Pick_On_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_gripper_pick_on_result", rclcpp::ParametersQoS());
    Set_Gripper_Pick_On_Cmd = this->create_subscription<rm_ros_interfaces::msg::Gripperpick>("rm_driver/set_gripper_pick_on_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Gripper_Pick_On_Callback,this,std::placeholders::_1),
        sub_opt3);
    /********************************************手爪力控夹取**********************************/
    Set_Gripper_Pick_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_gripper_pick_result", rclcpp::ParametersQoS());
    Set_Gripper_Pick_Cmd = this->create_subscription<rm_ros_interfaces::msg::Gripperpick>("rm_driver/set_gripper_pick_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Gripper_Pick_Callback,this,std::placeholders::_1),
        sub_opt3);
    /*****************************************手爪到达指定位置**********************************/
    Set_Gripper_Position_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_gripper_position_result", rclcpp::ParametersQoS());
    Set_Gripper_Position_Cmd = this->create_subscription<rm_ros_interfaces::msg::Gripperset>("rm_driver/set_gripper_position_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Gripper_Position_Callback,this,std::placeholders::_1),
        sub_opt3);
/*******************************************************************************end*****************************************************************/

/********************************************************************末端工具-五指灵巧手控制************************************************************/
    /****************************************设置灵巧手手势序号**********************************/
    Set_Hand_Posture_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_posture_result", rclcpp::ParametersQoS());
    Set_Hand_Posture_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handposture>("rm_driver/set_hand_posture_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Posture_Callback,this,std::placeholders::_1),
        sub_opt3);
    /***************************************设置灵巧手动作序列序号*********************************/
    Set_Hand_Seq_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_seq_result", rclcpp::ParametersQoS());
    Set_Hand_Seq_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handseq>("rm_driver/set_hand_seq_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Seq_Callback,this,std::placeholders::_1),
        sub_opt3);
    /*******************************************设置灵巧手角度************************************/
    Set_Hand_Angle_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_angle_result", rclcpp::ParametersQoS());
    Set_Hand_Angle_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handangle>("rm_driver/set_hand_angle_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Angle_Callback,this,std::placeholders::_1),
        sub_opt3);
    /*******************************************设置灵巧手速度************************************/
    Set_Hand_Speed_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_speed_result", rclcpp::ParametersQoS());
    Set_Hand_Speed_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handspeed>("rm_driver/set_hand_speed_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Speed_Callback,this,std::placeholders::_1),
        sub_opt3);
    /*******************************************设置灵巧手力度************************************/
    Set_Hand_Force_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_force_result", rclcpp::ParametersQoS());
    Set_Hand_Force_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handforce>("rm_driver/set_hand_force_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Force_Callback,this,std::placeholders::_1),
        sub_opt3);
    /*******************************************设置灵巧手角度跟随************************************/
    Set_Hand_Follow_Angle_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_follow_angle_result", rclcpp::ParametersQoS());
    Set_Hand_Follow_Angle_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handangle>("rm_driver/set_hand_follow_angle_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Follow_Angle_Callback,this,std::placeholders::_1),
        sub_opt3);
    /*******************************************设置灵巧手姿势跟随************************************/
    Set_Hand_Follow_Pos_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_hand_follow_pos_result", rclcpp::ParametersQoS());
    Set_Hand_Follow_Pos_Cmd = this->create_subscription<rm_ros_interfaces::msg::Handangle>("rm_driver/set_hand_follow_pos_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Hand_Follow_Pos_Callback,this,std::placeholders::_1),
        sub_opt3);
/*******************************************************************************end*****************************************************************/

/********************************************************************升降机构************************************************************/
    /****************************************设置升降机构速度**********************************/
    Set_Lift_Speed_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_lift_speed_result", rclcpp::ParametersQoS());
    Set_Lift_Speed_Cmd = this->create_subscription<rm_ros_interfaces::msg::Liftspeed>("rm_driver/set_lift_speed_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Lift_Speed_Callback,this,std::placeholders::_1),
        sub_opt3);
    /****************************************设置升降机构高度**********************************/
    Set_Lift_Height_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_lift_height_result", rclcpp::ParametersQoS());
    Set_Lift_Height_Cmd = this->create_subscription<rm_ros_interfaces::msg::Liftheight>("rm_driver/set_lift_height_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Lift_Height_Callback,this,std::placeholders::_1),
        sub_opt3);
    /****************************************获取升降机构状态**********************************/
    Get_Lift_State_Result = this->create_publisher<rm_ros_interfaces::msg::Liftstate>("rm_driver/get_lift_state_result", rclcpp::ParametersQoS());
    Get_Lift_State_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_lift_state_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Lift_State_Callback,this,std::placeholders::_1),
        sub_opt3);
/*******************************************************************************end*****************************************************************/

/********************************************************************拓展关节************************************************************/
    /****************************************设置拓展关节速度**********************************/
    Set_Expand_Speed_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_expand_speed_result", rclcpp::ParametersQoS());
    Set_Expand_Speed_Cmd = this->create_subscription<std_msgs::msg::Int32>("rm_driver/set_expand_speed_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Expand_Speed_Callback,this,std::placeholders::_1),
        sub_opt3);
    /****************************************设置拓展关节高度**********************************/
    Set_Expand_Pos_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/set_expand_pos_result", rclcpp::ParametersQoS());
    Set_Expand_Pos_Cmd = this->create_subscription<rm_ros_interfaces::msg::Expandpos>("rm_driver/set_expand_pos_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Set_Expand_Pos_Callback,this,std::placeholders::_1),
        sub_opt3);
    /****************************************获取拓展关节状态**********************************/
    Get_Expand_State_Result = this->create_publisher<rm_ros_interfaces::msg::Expandstate>("rm_driver/get_expand_state_result", rclcpp::ParametersQoS());
    Get_Expand_State_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_expand_state_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Expand_State_Callback,this,std::placeholders::_1),
        sub_opt3);
/*******************************************************************************end*****************************************************************/

    /***************************************************获取机械臂当前状态********************************************/
    Get_Current_Arm_Original_State_Result = this->create_publisher<rm_ros_interfaces::msg::Armoriginalstate>("rm_driver/get_current_arm_original_state_result", rclcpp::ParametersQoS());
    Get_Current_Arm_State_Result = this->create_publisher<rm_ros_interfaces::msg::Armstate>("rm_driver/get_current_arm_state_result", rclcpp::ParametersQoS());
    Get_Current_Arm_State_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_current_arm_state_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Current_Arm_State_Callback,this,std::placeholders::_1),
        sub_opt2);
/*********************************************************************六维力***************************************************************/
    /*****************************************************六维力数据清零**********************************************/
    Clear_Force_Data_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/clear_force_data_result", rclcpp::ParametersQoS());
    Clear_Force_Data_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/clear_force_data_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Clear_Force_Data_Callback,this,std::placeholders::_1),
        sub_opt2);
    /******************************************************获取六维力数据************************************************/
    /***************************************************传感器受到的外力数据***********************************************/
    Get_Force_Data_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/get_force_data_result", rclcpp::ParametersQoS());
    /***************************************************系统受到的外力数据***********************************************/
    Get_Zero_Force_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/get_zero_force_data_result", rclcpp::ParametersQoS());
    /************************************************工作坐标系下系统受到的外力数据******************************************/
    Get_Work_Zero_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/get_work_force_data_result", rclcpp::ParametersQoS());
    /***********************************************工具坐标系下系统受到的外力数据********************************************/
    Get_Tool_Zero_Result = this->create_publisher<rm_ros_interfaces::msg::Sixforce>("rm_driver/get_tool_force_data_result", rclcpp::ParametersQoS());
    Get_Force_Data_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/get_force_data_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Get_Force_Data_Callback,this,std::placeholders::_1),
        sub_opt2);
/*******************************************************************************end*****************************************************************/

/*********************************************************************系统配置***************************************************************/
    /*****************************************************清除系统错误**********************************************/
    Clear_System_Err_Result = this->create_publisher<std_msgs::msg::Bool>("rm_driver/clear_system_err_result", rclcpp::ParametersQoS());
    Clear_System_Err_Cmd = this->create_subscription<std_msgs::msg::Empty>("rm_driver/clear_system_err_cmd",rclcpp::ParametersQoS(),
        std::bind(&RmArm::Arm_Clear_System_Err_Callback,this,std::placeholders::_1),
        sub_opt2);
/*******************************************************************************end*****************************************************************/
}   



int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int status = EXIT_SUCCESS;
    try {
        rm_driver::SdkRuntime<RM_Service> sdk(Rm_Api);
        Rm_Api.rm_get_arm_event_call_back([](rm_event_push_data_t event) { guarded_dispatch.event(event); });
        Rm_Api.rm_realtime_arm_state_call_back(Udp_Robot_Status_Callback);
        while (rclcpp::ok()) {
            rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 8, true);
            auto node = std::make_shared<RmArm>();
            auto udpnode = std::make_shared<UdpPublisherNode>(
                node->handle(), node->get_parameter("arm_ip").as_string(),
                [&executor]() { guarded_dispatch.disconnected(); executor.cancel(); });
            executor.add_node(node);
            executor.add_node(udpnode);
            // 等待所有 ROS 回调返回后，才能释放旧句柄并重连。
            executor.spin();
        }
    } catch (const std::exception &error) {
        if (rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rm_driver"), "%s", error.what());
            status = EXIT_FAILURE;
        }
    }
    rclcpp::shutdown();
    return status;
}
