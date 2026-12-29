#pragma once

#include <string>
#include <optional>
#include <variant>
#include <vector>
#include <memory>
#include <algorithm>

#include <rclcpp/time.hpp>
#include "rclcpp/clock.hpp"

#include <mrs_lib/errorgraph/node_id.h>

#include <mrs_msgs/msg/errorgraph_error.hpp>
#include <mrs_msgs/msg/errorgraph_element.hpp>
#include <mrs_msgs/msg/errorgraph.hpp>

namespace mrs_lib
{
  namespace errorgraph
  {
    using errorgraph_error_msg_t = mrs_msgs::msg::ErrorgraphError;
    using errorgraph_element_msg_t = mrs_msgs::msg::ErrorgraphElement;

    /**
     * \brief A graph of the errors of ROS nodes, used to find their causes.
     *
     * Each node reports its errors and the nodes and topics it is waiting for (see \ref ErrorPublisher).
     * The graph connects every element (a node or a topic) with the elements it is waiting for.
     *
     * Definitions:
     * - **Error root**: an element with a problem that nothing it waits for explains, i.e. a cause to look at first. The
     *   exact rule is at \ref get_graph().
     * - **Dependency loop**: elements that wait for themselves, directly or through others, e.g. a -> b -> a. Each of them
     *   is an error root.
     * - **Expected publisher**: the node that should publish a topic, as reported by the node waiting for the topic. If it
     *   is in the graph and not healthy, the topic waits for it, and the root is searched there. Otherwise the topic
     *   itself is the error root.
     *
     * Example:
     * \code{.cpp}
     * Errorgraph errorgraph(node->get_clock());
     *
     * // for each mrs_msgs::msg::ErrorgraphElementArray received from the ErrorPublishers
     * for (const auto& element : msg->elements)
     *   errorgraph.add_element_from_msg(element);
     *
     * // periodically
     * const Errorgraph::graph_t graph = errorgraph.get_graph();
     * for (const auto& root : graph.error_roots)
     * {
     *   if (const auto* node_info = std::get_if<Errorgraph::node_info_t>(&root))
     *     std::cout << node_info->source_node << " has a problem\n";
     *   else if (const auto* topic_info = std::get_if<Errorgraph::topic_info_t>(&root))
     *     std::cout << topic_info->source_node << " is missing " << topic_info->topic_name << "\n";
     * }
     * \endcode
     *
     * \note The class is not thread-safe.
     *
     * \see https://github.com/ctu-mrs/mrs_errorgraph_viewer draws the graph that DiagnosticsManager publishes.
     */
    class Errorgraph
    {
    public:
      /**
       * \brief Constructs an empty Errorgraph.
       *
       * \param clock                  Clock used for timestamping and staleness detection.
       * \param not_reporting_timeout  A node without a report for longer than this is not reporting. It has to be longer
       *                               than the `publish_period` of the ErrorPublishers.
       */
      explicit Errorgraph(rclcpp::Clock::SharedPtr clock, const rclcpp::Duration& not_reporting_timeout = rclcpp::Duration::from_seconds(3.0))
          : clock_(clock), not_reporting_timeout_(not_reporting_timeout), now_(static_cast<int64_t>(0), clock->get_clock_type())
      {
      }

      /* error_t //{ */

      /**
       * \brief Represents a single error reported by a node.
       *
       * An error can be a general description, or a dependency indicator
       * (waiting for a specific node or topic).
       */
      struct error_t
      {
        rclcpp::Time stamp;                          ///< Timestamp when the error was reported.
        uint8_t type;                                ///< Error type (see the TYPE_ constants of ErrorgraphError).
        std::string description;                     ///< Description if this is a general error.
        std::optional<std::string> waited_for_topic; ///< Topic name if this is a "waiting for topic" error.
        std::optional<node_id_t> waited_for_node;    ///< Node ID if this is a "waiting for node" error.
        std::optional<node_id_t> expected_publisher; ///< Expected publisher of the topic if this is a "waiting for topic" error and it is known.

        /**
         * \brief Checks if this error is a wait for a topic or a node.
         *
         * \return true if this error is a wait, false for a general error.
         */
        inline bool is_waiting_for() const
        {
          return is_waiting_for_topic() || is_waiting_for_node();
        }

        /**
         * \brief Checks if this error is a wait for a topic.
         *
         * \return true if this error is waiting for a topic.
         */
        inline bool is_waiting_for_topic() const
        {
          return type == errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC;
        }

        /**
         * \brief Checks if this error is a wait for a node.
         *
         * \return true if this error is waiting for a node.
         */
        inline bool is_waiting_for_node() const
        {
          return type == errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
        }

        /**
         * \brief Constructs the error from a ROS message.
         *
         * \param msg  The received ErrorgraphError message.
         */
        error_t(const errorgraph_error_msg_t& msg) : type(msg.type)
        {
          switch (msg.type)
          {
          case errorgraph_error_msg_t::TYPE_GENERAL:
            description = msg.description;
            break;
          case errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE:
            waited_for_node = node_id_t::from_msg(msg.waited_for_node);
            break;
          case errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC:
            waited_for_topic = msg.waited_for_topic;
            if (!msg.expected_publisher.node.empty() || !msg.expected_publisher.component.empty())
              expected_publisher = node_id_t::from_msg(msg.expected_publisher);
            break;
          }
          stamp = msg.stamp;
        }

        /**
         * \brief Converts the error to a ROS message.
         *
         * \return the ErrorgraphError message.
         */
        errorgraph_error_msg_t to_msg() const
        {
          errorgraph_error_msg_t ret;
          ret.stamp = stamp;
          ret.type = type;
          ret.description = description;
          if (waited_for_topic.has_value())
            ret.waited_for_topic = waited_for_topic.value();
          if (waited_for_node.has_value())
            ret.waited_for_node = waited_for_node.value().to_msg();
          if (expected_publisher.has_value())
            ret.expected_publisher = expected_publisher.value().to_msg();
          return ret;
        }
      };

      //}

      /* node_info_t //{ */

      /**
       * \brief Public view of a node element, as in a \ref graph_t snapshot.
       *
       * Contains a copy of the relevant data from the internal element representation,
       * without exposing graph-traversal internals.
       */
      struct node_info_t
      {
        node_id_t source_node;       ///< Node ID of this element.
        std::vector<error_t> errors; ///< List of errors reported by this node.
        rclcpp::Time stamp;          ///< Last time this element was updated.
        bool not_reporting;          ///< Whether this node has stopped reporting (stale).
      };

      //}

      /* topic_info_t //{ */

      /**
       * \brief Public view of a topic element, as in a \ref graph_t snapshot.
       *
       * Contains a copy of the relevant data from the internal element representation,
       * without exposing graph-traversal internals.
       */
      struct topic_info_t
      {
        std::string topic_name;                      ///< Topic name.
        node_id_t source_node;                       ///< The node waiting for the topic, in the roots (one entry per waiting node);
                                                     ///< empty otherwise.
        std::optional<node_id_t> expected_publisher; ///< The node expected to publish the topic, empty if unknown.
        rclcpp::Time stamp;                          ///< The waiting node's last report time in the roots; zero otherwise.
        bool not_reporting;                          ///< Whether the waiting node has stopped reporting, in the roots; false otherwise.
      };

      //}

      /**
       * \brief Type-safe variant representing either a node or topic element info.
       */
      using element_info_t = std::variant<node_info_t, topic_info_t>;

      /* graph_t //{ */

      /**
       * \brief One element of a \ref graph_t snapshot.
       */
      struct graph_element_t
      {
        size_t id;                       ///< ID of the element, unique within the graph; a node keeps it across snapshots, a topic may not.
        element_info_t info;             ///< The element's data.
        std::vector<size_t> waiting_for; ///< IDs of the elements this element is waiting for.
        bool error_root;                 ///< Whether this element is an error root, see \ref get_graph().
      };

      /**
       * \brief A snapshot of the whole graph, taken by \ref get_graph().
       */
      struct graph_t
      {
        rclcpp::Time stamp;                      ///< When the snapshot was taken.
        std::vector<graph_element_t> elements;   ///< All elements of the graph.
        std::vector<element_info_t> error_roots; ///< The error roots, see \ref get_graph().

        /**
         * \brief Converts the snapshot to a ROS message.
         *
         * \return the Errorgraph message.
         */
        mrs_msgs::msg::Errorgraph to_msg() const;
      };

      //}

      /* element_t //{ */

      /**
       * \brief Internal representation of a node or topic in the error dependency graph.
       *
       * Each element is either a ROS node (identified by \ref node_id_t) or a topic
       * (identified by name). Node elements carry a list of errors; topic elements
       * serve as intermediate vertices connecting nodes in the dependency graph.
       *
       * \note This type is used internally for graph operations. The snapshot
       * holds \ref element_info_t instead.
       */
      struct element_t
      {
        /**
         * \brief Whether an element represents a node or a topic.
         */
        enum class type_t
        {
          node,
          topic
        };

        size_t element_id; ///< Unique ID of this element within the graph.
        type_t type;       ///< Whether this is a node or topic element.

        std::string topic_name;                      ///< Topic name (only meaningful if type == topic).
        node_id_t source_node;                       ///< Source node ID (only meaningful if type == node).
        std::optional<node_id_t> expected_publisher; ///< Expected publisher of the topic, empty if unknown (only meaningful if type == topic).
        /**
         * \brief The expected publisher's element if it exists and is not healthy.
         *
         * Only meaningful if type == topic. The topic is then only waiting for it, so the roots are searched further in the publisher.
         * Set by \ref Errorgraph::prepare_graph().
         */
        element_t* unhealthy_publisher = nullptr;
        /**
         * \brief Whether a node is waiting for this topic.
         *
         * Only meaningful if type == topic.
         * Set by \ref Errorgraph::prepare_graph().
         */
        bool waited_for = false;
        bool not_reporting = false; ///< Whether this node stopped reporting, see \ref update_not_reporting(). Set by \ref Errorgraph::prepare_graph().

        std::vector<error_t> errors; ///< List of errors reported by this element (nodes only).
        rclcpp::Time stamp;          ///< Last time this element was updated from a message.

        std::vector<element_t*> parents;  ///< Elements that depend on (are waiting for) this element. Set by \ref Errorgraph::prepare_graph().
        std::vector<element_t*> children; ///< Elements that this element depends on (is waiting for). Set by \ref Errorgraph::prepare_graph().
        bool loop_root = false;           ///< Whether this element is in a dependency loop, see \ref waits_for_itself(). Set by \ref Errorgraph::build_graph().

        /**
         * \brief Constructs a node element.
         *
         * \param element_id   Unique ID of the element within the graph.
         * \param source_node  ID of the node.
         * \param clock        Clock of the graph, for the type of \ref stamp.
         */
        element_t(size_t element_id, const node_id_t& source_node, rclcpp::Clock::SharedPtr clock)
            : element_id(element_id), type(type_t::node), source_node(source_node), stamp(static_cast<int64_t>(0), clock->get_clock_type()){};

        /**
         * \brief Constructs a topic element.
         *
         * \param element_id          Unique ID of the element within the graph.
         * \param topic_name          Name of the topic.
         * \param expected_publisher  Expected publisher of the topic, empty if unknown.
         * \param clock               Clock of the graph, for the type of \ref stamp.
         */
        element_t(size_t element_id, const std::string& topic_name, const std::optional<node_id_t> expected_publisher, rclcpp::Clock::SharedPtr clock)
            : element_id(element_id),
              type(type_t::topic),
              topic_name(topic_name),
              expected_publisher(expected_publisher),
              stamp(static_cast<int64_t>(0), clock->get_clock_type()){};

        /**
         * \brief Returns the nodes this element is waiting for.
         *
         * \return pointers into \ref errors, valid until it changes.
         */
        inline std::vector<const node_id_t*> waited_for_nodes() const
        {
          std::vector<const node_id_t*> ret;
          ret.reserve(errors.size());
          for (const auto& el : errors)
          {
            if (el.waited_for_node.has_value())
              ret.push_back(&el.waited_for_node.value());
          }
          return ret;
        }

        /**
         * \brief Checks if the element has errors and all of them are waits.
         *
         * A topic only waits if its expected publisher is not healthy, see \ref unhealthy_publisher.
         *
         * \return true if the element only waits, false if it has no errors or an error of its own.
         *
         * \note Only valid after \ref Errorgraph::prepare_graph() for a topic.
         */
        inline bool is_only_waiting_for() const
        {
          if (type == type_t::topic)
            return unhealthy_publisher != nullptr;

          return !errors.empty() && std::all_of(std::begin(errors), std::end(errors), [](const auto& error) { return error.is_waiting_for(); });
        }

        /**
         * \brief Checks if this element has no errors and is reporting.
         *
         * \return true if the element is healthy.
         *
         * \note Only valid after \ref update_not_reporting().
         */
        inline bool is_no_error() const
        {
          return !is_not_reporting() && errors.empty();
        }

        /**
         * \brief Checks if this node is not reporting (stale).
         *
         * \return the result of the last \ref update_not_reporting(), always false for a topic.
         */
        inline bool is_not_reporting() const
        {
          return not_reporting;
        }

        /**
         * \brief Updates \ref not_reporting.
         *
         * \param now      The time to evaluate it at.
         * \param timeout  The longest time without a report.
         */
        inline void update_not_reporting(const rclcpp::Time& now, const rclcpp::Duration& timeout)
        {
          not_reporting = type != type_t::topic && now - stamp > timeout;
        }

        /**
         * \brief Checks if a node has a problem that nothing it waits for (\ref children) explains.
         *
         * \return true if the node has such a problem, false for a healthy node.
         *
         * \note Only valid after \ref Errorgraph::prepare_graph().
         */
        bool has_unexplained_problem() const
        {
          // a healthy node has no problem
          if (is_no_error())
            return false;

          // a problem of its own (not only waits)
          if (!is_only_waiting_for())
            return true;

          // only waits: unexplained if nothing it waits for explains the wait (a topic or a node with a problem would)
          const auto explains_wait = [](const element_t* child) { return child->type == element_t::type_t::topic || !child->is_no_error(); };
          return std::none_of(children.begin(), children.end(), explains_wait);
        }

        /**
         * \brief Checks if this element is an error root.
         *
         * The rule is at \ref Errorgraph::get_graph().
         *
         * \return true if the element is an error root.
         *
         * \note Only valid after \ref Errorgraph::build_graph().
         */
        bool is_error_root() const
        {
          // a topic is a root when someone waits for it and its expected publisher is not unhealthy (see element_t::unhealthy_publisher),
          // or when it is in a loop
          if (type == element_t::type_t::topic)
            return !parents.empty() && (!is_only_waiting_for() || loop_root);

          // a node in a loop of waits, or with a problem that nothing it waits for explains (so a healthy node is never a root)
          return loop_root || has_unexplained_problem();
        }

        /**
         * \brief Checks if this element is in a dependency loop.
         *
         * It is if it waits for itself through the elements it waits for (\ref children).
         *
         * \return true if the element is in a loop.
         *
         * \note Only valid after \ref Errorgraph::prepare_graph().
         */
        bool waits_for_itself() const;

        /**
         * \brief Resets the members used when building the graph.
         *
         * These are the ones set by \ref Errorgraph::prepare_graph() and \ref Errorgraph::build_graph(), except \ref not_reporting.
         */
        void reset_graph_helpers()
        {
          children.clear();
          parents.clear();
          loop_root = false;
          waited_for = false;
          unhealthy_publisher = nullptr;
        }

        /**
         * \brief Returns the element as it is.
         *
         * \return the element as a public element_info_t variant; a topic without the nodes waiting for it.
         */
        element_info_t to_info() const;

        /**
         * \brief Returns the element as \ref graph_t::error_roots lists it.
         *
         * \return a node once, a topic once per node waiting for it.
         *
         * \note Only valid after \ref Errorgraph::prepare_graph().
         */
        std::vector<element_info_t> to_root_infos() const;
      };

      //}

    private:
      std::vector<std::unique_ptr<element_t>> elements_; ///< All elements of the graph.
      rclcpp::Clock::SharedPtr clock_;                   ///< Clock used for timestamping and staleness detection.
      rclcpp::Duration not_reporting_timeout_;           ///< Limit for \ref element_t::not_reporting.
      rclcpp::Time now_;                                 ///< The time \ref prepare_graph() evaluated the elements at, so one query uses one time.

      /**
       * \brief Returns the elements that an element is waiting for.
       *
       * Each element once, those not in the graph are skipped.
       *
       * \param by_element  The waiting element.
       *
       * \return raw (non-owning) pointers to the elements.
       */
      std::vector<element_t*> find_elements_waited_for(const element_t& by_element);

      /**
       * \brief Returns the element of a node.
       *
       * \param node_id  ID of the node.
       *
       * \return a raw (non-owning) pointer to the element if found, nullptr otherwise.
       */
      element_t* find_node_element_mutable(const node_id_t& node_id);

      /**
       * \brief Returns the element of a topic with exactly this expected publisher.
       *
       * A topic has a separate element for each expected publisher, an unknown one included.
       *
       * \param topic_name          Name of the topic.
       * \param expected_publisher  Expected publisher of the topic, empty if unknown.
       *
       * \return a raw (non-owning) pointer to the element if found, nullptr otherwise.
       */
      element_t* find_topic_element_mutable(const std::string& topic_name, const std::optional<node_id_t>& expected_publisher);

      /**
       * \brief Updates the elements and connects them.
       *
       * - Adds the missing elements and removes the topics nobody waits for.
       * - Refreshes \ref element_t::not_reporting and \ref element_t::unhealthy_publisher.
       * - Fills \ref element_t::children and \ref element_t::parents.
       */
      void prepare_graph();

      /**
       * \brief Prepares the graph and marks the dependency loops.
       *
       * Calls \ref prepare_graph() and sets \ref element_t::loop_root. \ref get_graph() calls it first.
       */
      void build_graph();

      /**
       * \brief Adds an element of a topic.
       *
       * \param topic_name          Name of the topic.
       * \param expected_publisher  Expected publisher of the topic, empty if unknown.
       *
       * \return a raw (non-owning) pointer to the new element.
       */
      element_t* add_new_element(const std::string& topic_name, const std::optional<node_id_t>& expected_publisher = std::nullopt);

      /**
       * \brief Adds an element of a node.
       *
       * \param node_id  ID of the node.
       *
       * \return a raw (non-owning) pointer to the new element.
       */
      element_t* add_new_element(const node_id_t& node_id);

      size_t last_element_id = 0; ///< ID of the next new element.

    public:
      /**
       * \brief Takes a snapshot of the whole graph and its error roots.
       *
       * A healthy node reports and has no errors. It is never an error root.
       *
       * A node is an error root if:
       * - it has an error of its own (not only "waiting for"),
       * - it is not reporting (never, or not within the `not_reporting_timeout`) and waits for nothing,
       * - it waits only for healthy nodes, or
       * - it is in a dependency loop.
       *
       * A topic that a node is waiting for is an error root if its expected publisher is unknown, not in the graph or
       * healthy, or if the topic is in a dependency loop. It is listed once per waiting node (\ref
       * topic_info_t::source_node).
       *
       * \return all elements with the IDs of the elements they are waiting for, and the error roots.
       */
      graph_t get_graph();

      /**
       * \brief Adds or updates an element from a received ROS message.
       *
       * The errors and the stamp of an existing element are replaced. The elements are connected at the next \ref get_graph().
       *
       * \param msg  The received ErrorgraphElement message.
       */
      void add_element_from_msg(const errorgraph_element_msg_t& msg);
    };

  } // namespace errorgraph
} // namespace mrs_lib
