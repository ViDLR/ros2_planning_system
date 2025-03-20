// Copyright 2019 Intelligent Robotics Lab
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

#include "plansys2_planner/PlannerClient.hpp"

#include <optional>
#include <algorithm>
#include <string>
#include <vector>
#include <memory>

namespace plansys2
{

PlannerClient::PlannerClient()
{
  node_ = rclcpp::Node::make_shared("planner_client");

  get_plan_client_ = node_->create_client<plansys2_msgs::srv::GetPlan>("planner/get_plan");

  get_multi_path_plan_client_ = node_->create_client<plansys2_msgs::srv::GetPlanMultiPathPlan>("planner/get_multi_path_plan");

  double timeout;
  node_->declare_parameter("plan_solver_timeout", timeout);

  node_->get_parameter("plan_solver_timeout", timeout);
  solver_timeout_ = rclcpp::Duration((int32_t)timeout, 0);
  // RCLCPP_INFO(
  //   node_->get_logger(), "Planner CLient created with timeout %g",
  //   solver_timeout_.seconds());
}

std::vector<plansys2_msgs::msg::Plan> PlannerClient::getMultiPathPlan(
  const std::string &domain, 
  const std::string &problem,
  const std::string &node_namespace, 
  const rclcpp::Duration solver_timeout,
  const std::string &mode, 
  const std::vector<std::string> &paths)
{
  while (!get_multi_path_plan_client_->wait_for_service(std::chrono::seconds(30))) {
    if (!rclcpp::ok()) {
      return {};
    }
    RCLCPP_ERROR_STREAM(
      node_->get_logger(),
      get_plan_client_->get_service_name() <<
        " service client: waiting for service to appear...");
  }
  
  RCLCPP_INFO(node_->get_logger(), "Calling Get Multi-Path Plan service");

  auto request = std::make_shared<plansys2_msgs::srv::GetPlanMultiPathPlan::Request>();
  request->domain = domain;
  request->problem = problem;
  request->mode = mode;
  request->paths = paths;

  auto future_result = get_multi_path_plan_client_->async_send_request(request);

  auto outresult = rclcpp::spin_until_future_complete(node_, future_result, 
    std::chrono::seconds(300));

  if (outresult != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node_->get_logger(), "Get Multi-Path Plan service call failed.");
    return {};
  }

  auto result = future_result.get();
  if (result->success) {
    RCLCPP_INFO(node_->get_logger(), "Successfully retrieved multi-path plans. Found %lu plans.", result->plans.size());

    std::vector<std::string> found_paths;
    size_t plan_idx = 0;
    for (const auto &plan : result->plans) {
        // Generate path names based on the expected structure
        std::string path_name = "PATH_" + std::to_string(plan_idx);
        found_paths.push_back(path_name);
        plan_idx++;
    }

    RCLCPP_INFO(node_->get_logger(), "Paths received: [%s]", fmt::format("{}", fmt::join(found_paths, ", ")).c_str());

    return result->plans;
  } else {
    RCLCPP_ERROR(node_->get_logger(), "Failed: %s", result->error_info.c_str());
    return {};
  }
}





std::optional<plansys2_msgs::msg::Plan>
PlannerClient::getPlan(
  const std::string & domain, const std::string & problem,
  const std::string & node_namespace)
{
  while (!get_plan_client_->wait_for_service(std::chrono::seconds(30))) {
    if (!rclcpp::ok()) {
      return {};
    }
    RCLCPP_ERROR_STREAM(
      node_->get_logger(),
      get_plan_client_->get_service_name() <<
        " service  client: waiting for service to appear...");
  }
  int32_t timeout = solver_timeout_.seconds();
  if (timeout <= 0) {
    std::string timeout_str = "Get Plan service called with negative timed out:";
    timeout_str += std::to_string(timeout);
    timeout_str += ". Setting to 15 seconds";
    RCLCPP_ERROR(node_->get_logger(), timeout_str.c_str());
    timeout = 15;
  }

  RCLCPP_INFO(node_->get_logger(), "Get Plan service call with time out %d", timeout);

  auto request = std::make_shared<plansys2_msgs::srv::GetPlan::Request>();
  request->domain = domain;
  request->problem = problem;

  auto future_result = get_plan_client_->async_send_request(request);

  auto outresult = rclcpp::spin_until_future_complete(
    node_, future_result,
    std::chrono::seconds(timeout));
  if (outresult != rclcpp::FutureReturnCode::SUCCESS) {
    if (outresult == rclcpp::FutureReturnCode::TIMEOUT) {
      RCLCPP_ERROR(node_->get_logger(), "Get Plan service call timed out");
    } else {
      RCLCPP_ERROR(node_->get_logger(), "Get Plan service call failed");
    }
    return {};
  }

  auto result = *future_result.get();

  if (result.success) {
    return result.plan;
  } else {
    RCLCPP_ERROR_STREAM(
      node_->get_logger(),
      get_plan_client_->get_service_name() << ": " <<
        result.error_info);
    return {};
  }
}

}  // namespace plansys2
