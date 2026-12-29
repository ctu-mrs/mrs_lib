#pragma once

#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/errorgraph/node_id.h>
#include <mrs_msgs/msg/errorgraph_element_array.hpp>
#include <mrs_lib/timer_handler.h>

namespace mrs_lib
{
  namespace errorgraph
  {

    /**
     * \brief Collects the errors of a node and publishes them periodically for the \ref Errorgraph.
     *
     * Report everything that prevents the node from working. The errors are cleared after each publishing, so report
     * an error again for as long as it lasts, more often than once per `publish_period`.
     *
     * Parts of a node that should be separate components in the Errorgraph (e.g. the estimators of a manager or the
     * plugin of a HW API) use \ref createComponent().
     *
     * All ErrorPublishers of a process with the same (remapped) topic `~/errors` share one publisher and one timer, e.g.
     * all nodes in a container: each period, one mrs_msgs::msg::ErrorgraphElementArray is published, with one element per
     * component, also for a component without errors. More publishers would lose messages with rmw_zenoh, which drops
     * those published concurrently from one process on one topic (https://github.com/ros2/rmw_zenoh/issues/1120).
     *
     * Example:
     * \code{.cpp}
     * enum class error_type_t : uint16_t { nan_in_odometry };
     *
     * // keep both as long as the node runs, e.g. as members
     * ErrorPublisher error_publisher(node, node->get_clock(), "EstimationManager", "main");
     * const auto lat_gps = error_publisher.createComponent("lat_gps");
     *
     * // in a timer, while the problems last
     * error_publisher.addGeneralError(error_type_t::nan_in_odometry, "NaN in odometry");
     * error_publisher.addWaitingForTopicError("/uav1/hw_api/gnss", {"HwApiManager", "main"});
     * lat_gps->addWaitingForNodeError({"HwApiManager", "main"});
     * \endcode
     */
    class ErrorPublisher
    {
    public:
      /**
       * \brief Type of the ID used to avoid duplication of errors when using addGeneralError.
       */
      using error_id_t = uint16_t;

    private:
      /**
       * \brief An error waiting to be published.
       */
      struct error_wrapper_t
      {
        std::optional<error_id_t> id;       ///< ID of a general error, empty for the other errors.
        mrs_msgs::msg::ErrorgraphError msg; ///< The error as it will be published.
      };

      /**
       * \brief A component of the node with its errors.
       */
      struct component_t
      {
        std::string node_name;               ///< Name of the node.
        std::string name;                    ///< Name of the component.
        std::vector<error_wrapper_t> errors; ///< Errors added since the last publishing.
        std::optional<rclcpp::Time> joined;  ///< When it joined a running shared publisher, empty once it was published.
      };

      /**
       * \brief The publisher, the timer and the components shared by all ErrorPublishers of the process with the same topic.
       */
      struct shared_t;

    public:
      /**
       * \brief Constructs the ErrorPublisher of a node.
       *
       * The first ErrorPublisher of the topic in the process creates the shared publisher and timer with its `node`, `clock` and
       * `publish_period`, the others use them. The `node` exists until the last of them is destroyed.
       * A node that joined later is published without errors only after a whole period, including its components created before that.
       *
       * \param node            The ROS2 node used for publisher advertisement and timer registration.
       * \param clock           The clock used for timestamping the published error messages.
       * \param node_name       Name of the ROS node used for filling out the node_id in the published error messages.
       * \param component_name  Name of the component used for filling out the node_id in the published error messages.
       * \param publish_period  How often will the aggregated errors be published.
       */
      ErrorPublisher(const rclcpp::Node::SharedPtr node, const rclcpp::Clock::SharedPtr clock, const std::string& node_name, const std::string& component_name,
                     const rclcpp::Rate& publish_period = rclcpp::Rate(1.0));

      /**
       * \brief Removes this component, with its errors that were not published yet.
       *
       * Its element is not published anymore, unless another component has the same name.
       * The publisher and the timer are destroyed with the last ErrorPublisher sharing them.
       */
      ~ErrorPublisher();

      ErrorPublisher(const ErrorPublisher&) = delete;
      ErrorPublisher& operator=(const ErrorPublisher&) = delete;
      ErrorPublisher(ErrorPublisher&&) = delete;
      ErrorPublisher& operator=(ErrorPublisher&&) = delete;

      /**
       * \brief Creates an ErrorPublisher for another component of the same node.
       *
       * It shares the publisher and the timer of this one, its errors are published in the same
       * mrs_msgs::msg::ErrorgraphElementArray, as an element with `component_name` and the node name of this one.
       * Components with the same name are published as one element, but repeated errors are merged only within one component.
       * The returned ErrorPublisher can outlive this one.
       *
       * \param component_name  Name of the component used for filling out the node_id in the published error messages.
       *
       * \return the ErrorPublisher of the new component.
       */
      std::unique_ptr<ErrorPublisher> createComponent(const std::string& component_name);

      /**
       * \brief Publishes all errors and exits the process.
       *
       * The errors of all components sharing the publisher are published, then rclcpp::shutdown() is called.
       *
       * \param shutdown_delay  How long to wait (in real time) between the publishing and rclcpp::shutdown(), so that the subscribers receive the message.
       */
      void flushAndShutdown(const rclcpp::Duration& shutdown_delay = rclcpp::Duration::from_seconds(1.0));

      /**
       * \brief Adds a custom error to be published in the next period.
       *
       * This method uses the `id` to distinguish between different error types and avoid error duplication.
       * If an element with the same `id` is found in the list of currently aggregated errors, it will be replaced
       * by the new one provided. Otherwise, a new error will be added to the list.
       *
       * \param id           The unique identification number of this error type for this ErrorPublisher.
       * \param description  A short and succinct description of the error.
       */
      void addGeneralError(const error_id_t id, const std::string& description);

      /**
       * \brief Adds a custom error with an ID from an enumeration.
       *
       * This overload just casts the `id` parameter to the `error_id_t` type so that you can call it with
       * your own enumeration type more easily without casting it yourself.
       *
       * \param id           The unique identification number of this error type for this ErrorPublisher.
       * \param description  A short and succinct description of the error.
       */
      template <typename enum_T>
        requires(std::is_enum_v<enum_T> && sizeof(std::underlying_type_t<enum_T>) <= sizeof(error_id_t))
      void addGeneralError(const enum_T id, const std::string& description)
      {
        addGeneralError(static_cast<error_id_t>(id), description);
      }

      /**
       * \brief Adds an error that only appears once.
       *
       * This overload assumes that the error is unique, so it cannot be duplicate and doesn't need an identifier.
       * Useful for errors during initialization that lead to termination of the node anyways.
       *
       * \param description  A short and succinct description of the error.
       */
      void addOneshotError(const std::string& description);

      /**
       * \brief Adds an error of the type `waiting_for_node`.
       *
       * Use this whenever your node is blocked because it waits for some kind of input from another node, such as
       * a transformation, messages, a service, etc. This helps construct the Errorgraph and decide which errors
       * are the root problems blocking the system. If you don't know the component of the node for the node_id,
       * use `main`.
       *
       * \param node_id  Identifier of the node and component that is being waited for. If the component is unknown, use `main`.
       */
      void addWaitingForNodeError(const node_id_t& node_id);

      /**
       * \brief Adds an error of the type `waiting_for_topic`.
       *
       * If the expected publisher of the topic is known, use the `expected_publisher` parameter to provide better information to the Errorgraph.
       *
       * \param topic_name          Full name of the topic that is being waited for.
       * \param expected_publisher  Identifier of the node and component that is expected to publish this topic. If unknown, leave unspecified.
       */
      void addWaitingForTopicError(const std::string& topic_name, const node_id_t& expected_publisher = {});


    private:
      /**
       * \brief Constructs the ErrorPublisher of another component of the same node.
       *
       * \param parent          An ErrorPublisher of the node.
       * \param component_name  Name of the component used for filling out the node_id in the published error messages.
       */
      ErrorPublisher(const ErrorPublisher& parent, const std::string& component_name);

      std::shared_ptr<shared_t> shared_;       ///< Shared with the other ErrorPublishers of the process with the same topic.
      std::shared_ptr<component_t> component_; ///< The component of this ErrorPublisher.
    };

  } // namespace errorgraph
} // namespace mrs_lib
