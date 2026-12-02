#include <mrs_lib/errorgraph/error_publisher.h>

#include <algorithm>
#include <atomic>
#include <memory>
#include <random>

#if USE_ROS_TIMER == 1
using TimerType = mrs_lib::ROSTimer;
#else
using TimerType = mrs_lib::ThreadTimer;
#endif

namespace mrs_lib
{
  namespace errorgraph
  {

    ErrorPublisher::ErrorPublisher(const rclcpp::Node::SharedPtr node, const rclcpp::Clock::SharedPtr clock, const std::string& node_name,
                                   const std::string& component_name, const rclcpp::Rate& publish_period)
        : node_(node), clock_(clock), node_name_(node_name), component_name_(component_name)
    {
      publisher_ = node_->create_publisher<mrs_msgs::msg::ErrorgraphElement>("~/errors", 10);

      cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

      mrs_lib::TimerHandlerOptions timer_opts_start;

      timer_opts_start.node = node_;
      timer_opts_start.autostart = false;
      timer_opts_start.callback_group = cbkgrp_timers_;

      {
        // start at a random phase of the period, so that the publishers started together (e.g. all nodes of a container at sim time 0)
        // do not publish at the same instant, rmw_zenoh drops messages published concurrently from one process on one topic
        // (https://github.com/ros2/rmw_zenoh/issues/1120); the first period is in [period, 2*period), so the first publication is not
        // earlier than without the random phase
        const std::chrono::nanoseconds period = publish_period.period();

        std::mt19937 generator(std::random_device{}());
        std::uniform_int_distribution<std::chrono::nanoseconds::rep> distribution(0, std::max<std::chrono::nanoseconds::rep>(period.count() - 1, 0));
        const std::chrono::nanoseconds first_period = period + std::chrono::nanoseconds(distribution(generator));

        // shared by all copies of the callback (ROSTimer keeps more than one)
        auto first_tick = std::make_shared<std::atomic<bool>>(true);

        auto callback_fcn = [this, period, first_tick]() {
          // after the random first period, continue with the regular one
          if (first_tick->exchange(false))
          {
            timer_publisher_->setPeriod(rclcpp::Duration(period));
          }
          publishErrors();
        };

        timer_publisher_ = std::make_unique<TimerType>(timer_opts_start, rclcpp::Rate(first_period), callback_fcn);

        // start the timer only after timer_publisher_ is set, the callback uses it
        timer_publisher_->start();
      }
    };

    void ErrorPublisher::flushAndShutdown()
    {
      publishErrors();
      timer_publisher_ = {};
      clock_->sleep_for(std::chrono::duration<double>(1.0));
      rclcpp::shutdown();
      exit(1);
    }

    void ErrorPublisher::addGeneralError(const error_id_t id, const std::string& description)
    {
      const auto now = clock_->now();
      std::scoped_lock lck(errors_mtx_);
      for (auto& error_wrapper : errors_)
      {
        if (error_wrapper.id.has_value() && error_wrapper.id.value() == id)
        {
          error_wrapper.msg.description = description;
          error_wrapper.msg.stamp = now;
          return;
        }
      }
      mrs_msgs::msg::ErrorgraphError msg;
      msg.type = mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL;
      msg.description = description;
      msg.stamp = now;
      errors_.push_back({id, std::move(msg)});
    }

    void ErrorPublisher::addOneshotError(const std::string& description)
    {
      const auto now = clock_->now();
      std::scoped_lock lck(errors_mtx_);
      mrs_msgs::msg::ErrorgraphError msg;
      msg.type = mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL;
      msg.description = description;
      msg.stamp = now;
      errors_.push_back({std::nullopt, std::move(msg)});
    }

    void ErrorPublisher::addWaitingForTopicError(const std::string& topic_name)
    {
      const auto now = clock_->now();
      std::scoped_lock lck(errors_mtx_);
      for (auto& error_wrapper : errors_)
      {
        if (error_wrapper.msg.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC && error_wrapper.msg.waited_for_topic == topic_name)
        {
          error_wrapper.msg.stamp = now;
          return;
        }
      }
      mrs_msgs::msg::ErrorgraphError msg;
      msg.type = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC;
      msg.stamp = now;
      msg.waited_for_topic = topic_name;
      errors_.push_back({std::nullopt, std::move(msg)});
    }

    void ErrorPublisher::addWaitingForTopicError(const std::string& topic_name, const node_id_t& expected_publisher)
    {
      const auto now = clock_->now();
      std::scoped_lock lck(errors_mtx_);
      for (auto& error_wrapper : errors_)
      {
        if (error_wrapper.msg.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC && error_wrapper.msg.waited_for_topic == topic_name)
        {
          error_wrapper.msg.stamp = now;
          return;
        }
      }
      mrs_msgs::msg::ErrorgraphError msg;
      msg.type = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC;
      msg.stamp = now;
      msg.waited_for_topic = topic_name;
      msg.expected_publisher.node = expected_publisher.node;
      msg.expected_publisher.component = expected_publisher.component;
      errors_.push_back({std::nullopt, std::move(msg)});
    }

    void ErrorPublisher::addWaitingForNodeError(const node_id_t& node_id)
    {
      const auto now = clock_->now();
      std::scoped_lock lck(errors_mtx_);
      for (auto& error_wrapper : errors_)
      {
        if (error_wrapper.msg.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE && error_wrapper.msg.waited_for_node.node == node_id.node
            && error_wrapper.msg.waited_for_node.component == node_id.component)
        {
          error_wrapper.msg.stamp = now;
          return;
        }
      }
      mrs_msgs::msg::ErrorgraphError msg;
      msg.type = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE;
      msg.stamp = now;
      msg.waited_for_node.node = node_id.node;
      msg.waited_for_node.component = node_id.component;
      errors_.push_back({std::nullopt, std::move(msg)});
    }

    void ErrorPublisher::publishErrors()
    {
      std::scoped_lock lck(errors_mtx_);
      mrs_msgs::msg::ErrorgraphElement msg;
      msg.stamp = clock_->now();
      msg.source_node.node = node_name_;
      msg.source_node.component = component_name_;
      for (const auto& error_wrapper : errors_)
        msg.errors.emplace_back(error_wrapper.msg);
      publisher_->publish(msg);
      errors_.clear();
    }
  } // namespace errorgraph
} // namespace mrs_lib
