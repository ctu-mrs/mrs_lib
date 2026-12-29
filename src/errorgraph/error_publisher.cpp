#include <mrs_lib/errorgraph/error_publisher.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iterator>
#include <memory>
#include <mutex>
#include <random>
#include <thread>

#if USE_ROS_TIMER == 1
using TimerType = mrs_lib::ROSTimer;
#else
using TimerType = mrs_lib::ThreadTimer;
#endif

namespace mrs_lib
{
  namespace errorgraph
  {

    /* shared_t //{ */

    struct ErrorPublisher::shared_t
    {
      shared_t(const rclcpp::Node::SharedPtr& node, const rclcpp::Clock::SharedPtr& clock, const std::string& node_name, const rclcpp::Rate& publish_period)
          : node(node), clock(clock), node_name(node_name)
      {
        publisher = node->create_publisher<mrs_msgs::msg::ErrorgraphElementArray>("~/errors", 10);

        cbkgrp_timers = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        mrs_lib::TimerHandlerOptions timer_opts_start;

        timer_opts_start.node = node;
        timer_opts_start.autostart = false;
        timer_opts_start.callback_group = cbkgrp_timers;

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
              timer->setPeriod(rclcpp::Duration(period));
            }
            publish();
          };

          timer = std::make_unique<TimerType>(timer_opts_start, rclcpp::Rate(first_period), callback_fcn);

          // started by the ErrorPublisher constructor, once its component is registered
        }
      }

      void publish()
      {
        std::scoped_lock lck(errors_mtx);
        const auto now = clock->now();
        mrs_msgs::msg::ErrorgraphElementArray msg;
        for (const auto& component : components)
        {
          // components with the same name are published as one element
          auto element = std::find_if(msg.elements.begin(), msg.elements.end(),
                                      [&component](const mrs_msgs::msg::ErrorgraphElement& el) { return el.source_node.component == component->name; });
          if (element == msg.elements.end())
          {
            mrs_msgs::msg::ErrorgraphElement new_element;
            new_element.stamp = now;
            new_element.source_node.node = node_name;
            new_element.source_node.component = component->name;
            msg.elements.push_back(std::move(new_element));
            element = std::prev(msg.elements.end());
          }
          for (const auto& error_wrapper : component->errors)
            element->errors.emplace_back(error_wrapper.msg);
          component->errors.clear();
        }
        publisher->publish(msg);
      }

      rclcpp::Node::SharedPtr node;
      rclcpp::Clock::SharedPtr clock;
      std::string node_name;

      std::mutex errors_mtx;
      // in the order of creation, which is the order of the elements in the published message
      std::vector<std::shared_ptr<component_t>> components;

      rclcpp::CallbackGroup::SharedPtr cbkgrp_timers;
      rclcpp::Publisher<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr publisher;
      // the last member, so destroyed first; not reset() explicitly: that nulls it while a running first tick calls timer->setPeriod()
      std::unique_ptr<mrs_lib::MRSTimer> timer;
    };

    //}

    /* ErrorPublisher() (constructors, destructor) //{ */

    ErrorPublisher::ErrorPublisher(const rclcpp::Node::SharedPtr node, const rclcpp::Clock::SharedPtr clock, const std::string& node_name,
                                   const std::string& component_name, const rclcpp::Rate& publish_period)
        : ErrorPublisher(std::make_shared<shared_t>(node, clock, node_name, publish_period), component_name)
    {
      shared_->timer->start();
    }

    ErrorPublisher::ErrorPublisher(const std::shared_ptr<shared_t>& shared, const std::string& component_name)
        : shared_(shared), component_(std::make_shared<component_t>(component_t{component_name, {}}))
    {
      std::scoped_lock lck(shared_->errors_mtx);
      shared_->components.push_back(component_);
    }

    ErrorPublisher::~ErrorPublisher()
    {
      std::scoped_lock lck(shared_->errors_mtx);
      auto& components = shared_->components;
      components.erase(std::remove(components.begin(), components.end(), component_), components.end());
    }

    //}

    /* createComponent() //{ */

    std::unique_ptr<ErrorPublisher> ErrorPublisher::createComponent(const std::string& component_name)
    {
      // the constructor is private, so std::make_unique cannot be used
      return std::unique_ptr<ErrorPublisher>(new ErrorPublisher(shared_, component_name));
    }

    //}

    void ErrorPublisher::flushAndShutdown(const rclcpp::Duration& shutdown_delay)
    {
      shared_->publish();
      shared_->timer->stop();
      // not by the ROS clock, the simulated time may not be running
      std::this_thread::sleep_for(shutdown_delay.to_chrono<std::chrono::nanoseconds>());
      rclcpp::shutdown();
      exit(1);
    }

    void ErrorPublisher::addGeneralError(const error_id_t id, const std::string& description)
    {
      const auto now = shared_->clock->now();
      std::scoped_lock lck(shared_->errors_mtx);
      for (auto& error_wrapper : component_->errors)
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
      component_->errors.push_back({id, std::move(msg)});
    }

    void ErrorPublisher::addOneshotError(const std::string& description)
    {
      const auto now = shared_->clock->now();
      std::scoped_lock lck(shared_->errors_mtx);
      mrs_msgs::msg::ErrorgraphError msg;
      msg.type = mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL;
      msg.description = description;
      msg.stamp = now;
      component_->errors.push_back({std::nullopt, std::move(msg)});
    }

    void ErrorPublisher::addWaitingForTopicError(const std::string& topic_name, const node_id_t& expected_publisher)
    {
      const auto now = shared_->clock->now();
      std::scoped_lock lck(shared_->errors_mtx);
      for (auto& error_wrapper : component_->errors)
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
      component_->errors.push_back({std::nullopt, std::move(msg)});
    }

    void ErrorPublisher::addWaitingForNodeError(const node_id_t& node_id)
    {
      const auto now = shared_->clock->now();
      std::scoped_lock lck(shared_->errors_mtx);
      for (auto& error_wrapper : component_->errors)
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
      component_->errors.push_back({std::nullopt, std::move(msg)});
    }

  } // namespace errorgraph
} // namespace mrs_lib
