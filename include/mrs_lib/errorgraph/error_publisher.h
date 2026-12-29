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
     * plugin of a HW API) use \ref createComponent(). They share the publisher and the timer: each period, one
     * mrs_msgs::msg::ErrorgraphElementArray is published on `~/errors`, with one element per component, also for a
     * component without errors.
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
        std::string name;                    ///< Name of the component.
        std::vector<error_wrapper_t> errors; ///< Errors added since the last publishing.
      };

      /**
       * \brief The publisher, the timer and the components shared by all ErrorPublishers of the node.
       */
      struct shared_t;

    public:
      /**
       * \brief Constructs the ErrorPublisher of a node.
       *
       * \param node            The ROS2 node used for publisher advertisement and timer registration.
       * \param clock           The clock used for timestamping the published error messages.
       * \param node_name       Name of the ROS node used for filling out the node_id in the published error messages.
       * \param component_name  Name of the component used for filling out the node_id in the published error messages.
       * \param publish_period  How often will the aggregated errors be published (the first time after a random one to two periods).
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
       * \brief Constructs the ErrorPublisher of a component.
       *
       * \param shared          The shared publisher to use.
       * \param component_name  Name of the component used for filling out the node_id in the published error messages.
       */
      ErrorPublisher(const std::shared_ptr<shared_t>& shared, const std::string& component_name);

      std::shared_ptr<shared_t> shared_;       ///< Shared with the other ErrorPublishers of the node.
      std::shared_ptr<component_t> component_; ///< The component of this ErrorPublisher.
    };

  } // namespace errorgraph
} // namespace mrs_lib
