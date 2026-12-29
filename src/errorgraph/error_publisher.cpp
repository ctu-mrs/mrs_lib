#include <mrs_lib/errorgraph/error_publisher.h>
#include <mrs_lib/utility/owning_mutex.hpp>

#include <algorithm>
#include <chrono>
#include <iterator>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <utility>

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
      // by the topic, weak, so the last ErrorPublisher destroys the shared publisher
      inline static OwningMutex<std::unordered_map<std::string, std::weak_ptr<shared_t>>> registry;

      shared_t(const rclcpp::Node::SharedPtr& node, const rclcpp::Clock::SharedPtr& clock, const rclcpp::Rate& publish_period)
          : node(node), clock(clock), use_sim_time(node->get_parameter("use_sim_time").as_bool()), period(publish_period.period())
      {
        publisher = node->create_publisher<mrs_msgs::msg::ErrorgraphElementArray>("~/errors", 10);

        cbkgrp_timers = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        mrs_lib::TimerHandlerOptions timer_opts_start;

        timer_opts_start.node = node;
        timer_opts_start.autostart = false;
        timer_opts_start.callback_group = cbkgrp_timers;

        // started by the ErrorPublisher constructor, once its component is registered
        timer = std::make_unique<TimerType>(timer_opts_start, publish_period, [this]() { publish(); });
      }

      void publish()
      {
        // keeps the order of the messages, without blocking the nodes adding errors during the publishing
        std::scoped_lock publish_lck(publish_mtx);
        publisher->publish(take_errors());
      }

      mrs_msgs::msg::ErrorgraphElementArray take_errors()
      {
        std::scoped_lock lck(errors_mtx);
        const auto now = clock->now();
        mrs_msgs::msg::ErrorgraphElementArray msg;
        for (const auto& component : components)
        {
          // a component that joined less than a period ago had no time to report its errors yet, do not publish it as healthy
          if (component->joined.has_value())
          {
            // the simulated time was not received yet when it joined, count from now
            if (component->joined->nanoseconds() == 0)
              component->joined = now;
            if (component->errors.empty() && now - *component->joined < rclcpp::Duration(period))
              continue;
            component->joined.reset();
          }

          // components with the same name are published as one element
          auto element = std::find_if(msg.elements.begin(), msg.elements.end(), [&component](const mrs_msgs::msg::ErrorgraphElement& el) {
            return el.source_node.node == component->node_name && el.source_node.component == component->name;
          });
          if (element == msg.elements.end())
          {
            mrs_msgs::msg::ErrorgraphElement new_element;
            new_element.stamp = now;
            new_element.source_node.node = component->node_name;
            new_element.source_node.component = component->name;
            msg.elements.push_back(std::move(new_element));
            element = std::prev(msg.elements.end());
          }
          for (const auto& error_wrapper : component->errors)
            element->errors.emplace_back(error_wrapper.msg);
          if (!shutting_down)
            component->errors.clear();
        }
        return msg;
      }

      rclcpp::Node::SharedPtr node;
      rclcpp::Clock::SharedPtr clock;
      bool use_sim_time;
      std::chrono::nanoseconds period;

      std::mutex publish_mtx; // locked before errors_mtx
      std::mutex errors_mtx;
      // in the order of creation, which is the order of the elements in the published message
      std::vector<std::shared_ptr<component_t>> components;
      bool shutting_down = false; // the errors are kept, so that all following messages contain them

      rclcpp::CallbackGroup::SharedPtr cbkgrp_timers;
      rclcpp::Publisher<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr publisher;
      // the last member, so destroyed first
      std::unique_ptr<mrs_lib::MRSTimer> timer;
    };

    //}

    /* ErrorPublisher() (constructors, destructor) //{ */

    ErrorPublisher::ErrorPublisher(const rclcpp::Node::SharedPtr node, const rclcpp::Clock::SharedPtr clock, const std::string& node_name,
                                   const std::string& component_name, const rclcpp::Rate& publish_period)
        : component_(std::make_shared<component_t>(component_t{node_name, component_name, {}}))
    {
      const std::string topic_name = node->get_node_topics_interface()->resolve_topic_name("~/errors");

      auto registry = shared_t::registry.acquire();
      auto& registered = (*registry)[topic_name];
      shared_ = registered.lock();

      if (shared_)
      {
        if (shared_->use_sim_time != node->get_parameter("use_sim_time").as_bool())
          RCLCPP_ERROR(node->get_logger(), "ErrorPublisher: use_sim_time of this node differs from the shared publisher of '%s', using it anyway",
                       topic_name.c_str());

        if (shared_->period != publish_period.period())
          RCLCPP_WARN(node->get_logger(), "ErrorPublisher: the shared publisher of '%s' has a different period (%.3f s), using it anyway", topic_name.c_str(),
                      std::chrono::duration<double>(shared_->period).count());

        component_->joined = shared_->clock->now();
        std::scoped_lock lck(shared_->errors_mtx);
        shared_->components.push_back(component_);
        return;
      }

      shared_ = std::make_shared<shared_t>(node, clock, publish_period);
      registered = shared_;
      shared_->components.push_back(component_);
      shared_->timer->start();
    }

    ErrorPublisher::ErrorPublisher(const ErrorPublisher& parent, const std::string& component_name)
        : shared_(parent.shared_), component_(std::make_shared<component_t>(component_t{parent.component_->node_name, component_name, {}}))
    {
      std::scoped_lock lck(shared_->errors_mtx);
      component_->joined = parent.component_->joined;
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
      return std::unique_ptr<ErrorPublisher>(new ErrorPublisher(*this, component_name));
    }

    //}

    void ErrorPublisher::flushAndShutdown(const rclcpp::Duration& shutdown_delay)
    {
      {
        std::scoped_lock lck(shared_->errors_mtx);
        shared_->shutting_down = true;
      }
      shared_->timer->stop();
      shared_->publish();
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
