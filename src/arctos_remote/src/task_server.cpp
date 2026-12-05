/**
 * @file task_server.cpp
 * @brief Action server /task_server (arctos_interfaces/action/Alexa) that moves the arm to
 * a named pose with MoveIt: task 0 = home pose, task 1 = standby (all joints zero).
 *
 * Every goal ends in succeed, abort or canceled, so clients waiting for a result never hang.
 */
#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "arctos_interfaces/action/alexa.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit_msgs/action/move_group.hpp"

/** @brief Node that serves the task_server action and runs goals through MoveIt's "arm" group. */
class TaskServer : public rclcpp::Node
{
public:
    using Alexa = arctos_interfaces::action::Alexa;
    using GoalHandleAlexa = rclcpp_action::ServerGoalHandle<Alexa>;
    using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

    /** @brief Create the node and its action server. */
    explicit TaskServer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
        : Node("task_server", options)
    {
        using namespace std::placeholders;

        action_server_ = rclcpp_action::create_server<Alexa>(
            this,
            "task_server",
            std::bind(&TaskServer::handle_goal, this, _1, _2),
            std::bind(&TaskServer::handle_cancel, this, _1),
            std::bind(&TaskServer::handle_accepted, this, _1));

        RCLCPP_INFO(this->get_logger(), "Task server started");
    }

private:
    rclcpp_action::Server<Alexa>::SharedPtr action_server_;
    /** One MoveGroupInterface for all goals, created on the first goal (it needs shared_from_this
     *  and waits for move_group), so cancel can stop the trajectory execute() started. */
    std::shared_ptr<MoveGroupInterface> arm_move_group_;
    std::mutex move_group_mutex_;

    /** @brief Accept task numbers 0 and 1, reject anything else. */
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &uuid,
        std::shared_ptr<const Alexa::Goal> goal)
    {
        (void)uuid;
        RCLCPP_INFO(this->get_logger(), "Received goal request with task %d", goal->task_number);
        if (goal->task_number != 0 && goal->task_number != 1)
        {
            RCLCPP_ERROR(this->get_logger(), "Invalid task number %d", goal->task_number);
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    /** @brief Accept the cancel and stop the running trajectory, without blocking the executor. */
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleAlexa> goal_handle)
    {
        (void)goal_handle;
        RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
        std::shared_ptr<MoveGroupInterface> move_group;
        {
            std::lock_guard<std::mutex> lock(move_group_mutex_);
            move_group = arm_move_group_;
        }
        if (move_group)
        {
            move_group->stop();
        }
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    /** @brief Run the goal on its own thread so the executor is not blocked. */
    void handle_accepted(const std::shared_ptr<GoalHandleAlexa> goal_handle)
    {
        using namespace std::placeholders;
        std::thread{std::bind(&TaskServer::execute, this, _1), goal_handle}.detach();
    }

    /** @brief Return true once /robot_description is published and move_group's action is up.
     *
     *  MoveGroupInterface's constructor calls std::terminate (not a catchable exception) when
     *  it cannot load the robot model, so it is only built once both are available. */
    bool move_group_ready(std::chrono::seconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (this->count_publishers("/robot_description") == 0)
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        auto client = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(this, "move_action");
        auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        return client->wait_for_action_server(std::max(remaining, std::chrono::milliseconds(0)));
    }

    /** @brief Return the shared MoveGroupInterface for "arm", creating it on first use.
     *  @throws std::runtime_error if move_group is not running. */
    std::shared_ptr<MoveGroupInterface> move_group()
    {
        std::lock_guard<std::mutex> lock(move_group_mutex_);
        if (!arm_move_group_)
        {
            if (!move_group_ready(std::chrono::seconds(10)))
            {
                throw std::runtime_error("move_group is not running (no /robot_description or move_action)");
            }
            arm_move_group_ = std::make_shared<MoveGroupInterface>(shared_from_this(), "arm");
        }
        return arm_move_group_;
    }

    /** @brief End the goal as canceled if a cancel was requested, else as aborted. */
    void finish_failed(const std::shared_ptr<GoalHandleAlexa> &goal_handle, const char *reason)
    {
        auto result = std::make_shared<Alexa::Result>();
        result->success = false;
        if (goal_handle->is_canceling())
        {
            RCLCPP_INFO(this->get_logger(), "Goal canceled");
            goal_handle->canceled(result);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Goal aborted: %s", reason);
            goal_handle->abort(result);
        }
    }

    /** @brief Plan and execute the pose for the goal's task number, then report the result. */
    void execute(const std::shared_ptr<GoalHandleAlexa> goal_handle)
    {
        RCLCPP_INFO(this->get_logger(), "Executing goal");
        std::vector<double> arm_joint_goal;
        switch (goal_handle->get_goal()->task_number)
        {
        case 0:
            arm_joint_goal = {0.0, -1.37, 1.29, 0.0, -1.57, 0.0};
            break;
        case 1:
            arm_joint_goal = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            break;
        default:
            finish_failed(goal_handle, "invalid task number");
            return;
        }

        std::shared_ptr<MoveGroupInterface> arm;
        try
        {
            arm = move_group();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "MoveGroupInterface: %s", e.what());
            finish_failed(goal_handle, "move_group not available");
            return;
        }

        if (!arm->setJointValueTarget(arm_joint_goal))
        {
            finish_failed(goal_handle, "target outside joint limits");
            return;
        }
        MoveGroupInterface::Plan arm_plan;
        if (arm->plan(arm_plan) != moveit::core::MoveItErrorCode::SUCCESS)
        {
            finish_failed(goal_handle, "planning failed");
            return;
        }
        if (arm->execute(arm_plan) != moveit::core::MoveItErrorCode::SUCCESS)
        {
            finish_failed(goal_handle, "execution failed");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Goal succeeded");
        auto result = std::make_shared<Alexa::Result>();
        result->success = true;
        goal_handle->succeed(result);
    }
}; // class TaskServer

/** @brief Spin the task server. */
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TaskServer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
