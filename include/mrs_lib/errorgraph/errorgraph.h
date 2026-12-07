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
     * \brief A directed graph representing error dependencies between ROS nodes and topics.
     *
     * The Errorgraph aggregates error reports from nodes in the system (published as
     * \ref errorgraph_element_msg_t messages) and builds a dependency graph. Nodes report
     * which other nodes or topics they are waiting for, allowing the graph to trace error
     * propagation and identify root causes.
     *
     * Typical usage:
     * 1. Subscribe to error messages from all nodes in the system.
     * 2. Feed each element of each received `mrs_msgs::msg::ErrorgraphElementArray` (what ErrorPublisher publishes) to
     *    \ref add_element_from_msg().
     * 3. Query the graph using \ref find_error_roots(), \ref find_dependency_roots(), etc., or take a snapshot of the whole
     *    graph using \ref get_graph() (e.g. to publish it as a message).
     * 4. Optionally export the graph in DOT format using \ref write_dot() for visualization.
     *
     * \note **Return types:** Query methods return \ref element_info_t (a `std::variant<node_info_t, topic_info_t>`)
     * which contains a copy of the element's data.
     * Use std::get<node_info_t>(element_info) or std::get<topic_info_t>(element_info) to access the specific type.
     *
     * \see ErrorPublisher for the publishing side that nodes use to report errors.
     * \see ErroGraphViewer at https://github.com/ctu-mrs/mrs_errorgraph_viewer/blob/ros2/src/errorgraph_viewer.cpp
     * for an example of using the Errorgraph and visualizing it.
     */
    class Errorgraph
    {
    public:
      /**
       * \brief Construct an empty Errorgraph.
       * \param clock  Clock used for timestamping and staleness detection.
       */
      explicit Errorgraph(rclcpp::Clock::SharedPtr clock) : clock_(clock), now_(static_cast<int64_t>(0), clock->get_clock_type())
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

        /// \brief Returns true if this error indicates a dependency (waiting for a topic or node).
        inline bool is_waiting_for() const
        {
          return is_waiting_for_topic() || is_waiting_for_node();
        }

        /// \brief Returns true if this error is waiting for a topic.
        inline bool is_waiting_for_topic() const
        {
          return type == errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC;
        }

        /// \brief Returns true if this error is waiting for a node.
        inline bool is_waiting_for_node() const
        {
          return type == errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
        }

        /// \brief Returns true if this error is waiting for the given topic.
        inline bool is_waiting_for(const std::string& topic) const
        {
          return type == errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC && waited_for_topic.has_value() && waited_for_topic.value() == topic;
        }

        /// \brief Returns true if this error is waiting for the given node.
        inline bool is_waiting_for(const node_id_t& node_id) const
        {
          return type == errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE && waited_for_node.has_value() && waited_for_node.value() == node_id;
        }

        /// \brief Construct from a ROS message.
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

        /// \brief Convert to a ROS message.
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
       * \brief Public view of a node element, returned by query methods.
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

        /// \brief Convert to a ROS message.
        errorgraph_element_msg_t to_msg() const;
      };

      //}

      /* topic_info_t //{ */

      /**
       * \brief Public view of a topic element, returned by query methods.
       *
       * Contains a copy of the relevant data from the internal element representation,
       * without exposing graph-traversal internals.
       */
      struct topic_info_t
      {
        std::string topic_name;                      ///< Topic name.
        node_id_t source_node;                       ///< The node waiting for the topic, in the roots (one entry per waiting node);
                                                     ///< empty from find_element().
        std::optional<node_id_t> expected_publisher; ///< The node expected to publish the topic, empty if unknown.
        rclcpp::Time stamp;                          ///< The waiting node's last report time in the roots; zero otherwise.
        bool not_reporting;                          ///< Whether the waiting node has stopped reporting, in the roots; false otherwise.

        /// \brief Convert to a ROS message.
        errorgraph_element_msg_t to_msg() const;
      };

      //}

      /// \brief Type-safe variant representing either a node or topic element info.
      using element_info_t = std::variant<node_info_t, topic_info_t>;

      /* graph_t //{ */

      /// \brief One element of a \ref graph_t snapshot.
      struct graph_element_t
      {
        size_t id;                       ///< ID of the element, unique within the graph; a node keeps it across snapshots, a topic may not.
        element_info_t info;             ///< The element's data, as \ref find_element() returns it.
        std::vector<size_t> waiting_for; ///< IDs of the elements this element is waiting for.
        bool error_root;                 ///< Whether \ref find_error_roots() reports this element.
      };

      /// \brief A snapshot of the whole graph, taken by \ref get_graph().
      struct graph_t
      {
        rclcpp::Time stamp;                      ///< When the snapshot was taken.
        std::vector<graph_element_t> elements;   ///< All elements of the graph.
        std::vector<element_info_t> error_roots; ///< What \ref find_error_roots() returned when the snapshot was taken.

        /// \brief Convert to a ROS message.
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
       * \note This type is used internally for graph operations. Public API methods
       * return \ref element_info_t instead.
       */
      struct element_t
      {
        /// \brief Whether this element represents a node or a topic.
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
        static constexpr double DEFAULT_NOT_REPORTING_DELAY_SECONDS = 3.0;
        rclcpp::Duration not_reporting_delay = rclcpp::Duration::from_seconds(DEFAULT_NOT_REPORTING_DELAY_SECONDS);

        std::vector<element_t*> parents;  ///< Elements that depend on (are waiting for) this element.
        std::vector<element_t*> children; ///< Elements that this element depends on (is waiting for).
        bool visited = false;             ///< Set once this element has been fully processed by \ref Errorgraph::DFS().
        bool on_stack = false;            ///< Set while this element is an ancestor on the current \ref Errorgraph::DFS() path.
        bool loop_root = false;           ///< Set by \ref Errorgraph::DFS() when this element is a member of a genuine dependency loop.

        /// \brief Construct a node element.
        element_t(size_t element_id, const node_id_t& source_node, rclcpp::Clock::SharedPtr clock)
            : element_id(element_id), type(type_t::node), source_node(source_node), stamp(static_cast<int64_t>(0), clock->get_clock_type()){};

        /// \brief Construct a topic element.
        element_t(size_t element_id, const std::string& topic_name, const std::optional<node_id_t> expected_publisher, rclcpp::Clock::SharedPtr clock)
            : element_id(element_id),
              type(type_t::topic),
              topic_name(topic_name),
              expected_publisher(expected_publisher),
              stamp(static_cast<int64_t>(0), clock->get_clock_type()){};

        /// \brief Returns pointers to node IDs this element is waiting for.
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

        /// \brief Returns true if this element has any dependency errors.
        inline bool is_waiting_for() const
        {
          return std::any_of(std::begin(errors), std::end(errors), [](const auto& error) { return error.is_waiting_for(); });
        }

        /// \brief Returns true if the element has errors and all of them are "waiting for" dependencies,
        /// i.e. the element has no genuine error mixed in among its "waiting for" entries.
        ///
        /// A topic is only waiting for its expected publisher if that publisher is not healthy (see \ref
        /// unhealthy_publisher); otherwise the topic itself is the root, attributed to the nodes waiting for it.
        inline bool is_only_waiting_for() const
        {
          if (type == type_t::topic)
            return unhealthy_publisher != nullptr;

          return !errors.empty() && std::all_of(std::begin(errors), std::end(errors), [](const auto& error) { return error.is_waiting_for(); });
        }

        /// \brief Returns true if this element is waiting for the given node.
        inline bool is_waiting_for(const node_id_t& node_id) const
        {
          return std::any_of(std::begin(errors), std::end(errors), [node_id](const auto& error) { return error.is_waiting_for(node_id); });
        }

        /// \brief Returns true if this element has no errors and is actively reporting.
        inline bool is_no_error() const
        {
          return !is_not_reporting() && errors.empty();
        }

        /// \brief Returns true if this node element has stopped reporting (stale) at the last \ref update_not_reporting().
        inline bool is_not_reporting() const
        {
          return not_reporting;
        }

        /// \brief Evaluates whether this node element has stopped reporting (stale) at the given time.
        inline void update_not_reporting(const rclcpp::Time& now)
        {
          not_reporting = type != type_t::topic && now - stamp > not_reporting_delay;
        }

        /**
         * \brief Checks if a node has a problem that nothing in \p waited_for explains.
         *
         * \param waited_for  The list of elements that could explain the problem. Should be obtained with find_elements_waited_for(), passed as an extra
         * parameter for efficiency where this method is used.
         *
         * \return false for a healthy node.
         */
        bool has_unexplained_problem(const std::vector<element_t*>& waited_for) const
        {
          // a healthy node has no problem
          if (is_no_error())
            return false;

          // a problem of its own (not only waits)
          if (!is_only_waiting_for())
            return true;

          // only waits: unexplained if nothing it waits for explains the wait (a topic or a node with a problem would)
          const auto explains_wait = [](const element_t* child) { return child->type == element_t::type_t::topic || !child->is_no_error(); };
          return std::none_of(waited_for.begin(), waited_for.end(), explains_wait);
        }

        /**
         * \brief Returns true if this element is a root error.
         *
         * A genuine error of its own is a root even while the element also waits for something else.
         * For a topic, this means that it is a root iff it does not wait for its expected publisher.
         * For a node, it is a root iff it has a problem that nothing it waits for explains.
         *
         * The elements waited for by this element can optionally be specified, which is used in DFS while the graph
         * is only being built and the `children` member is thus potentially not yet filled out.
         *
         * \note loop_root is filled out in build_graph(), so loop-based root errors are only detected after the graph was built.
         *
         * \param waited_for_ptr The elements waited for by this element if `children` is not filled out yet.
         * \return true iff it is a root error and the graph was built.
         */
        bool is_error_root(const std::vector<element_t*>* waited_for_ptr = nullptr) const
        {
          // a topic is a root when someone waits for it and its expected publisher is not unhealthy (see element_t::unhealthy_publisher),
          // or when it is in a loop
          if (type == element_t::type_t::topic)
            return !parents.empty() && (!is_only_waiting_for() || loop_root);

          const auto& waited_for = waited_for_ptr == nullptr ? children : *waited_for_ptr;

          // a node in a loop of waits, or with a problem that nothing it waits for explains (so a healthy node is never a root)
          return loop_root || has_unexplained_problem(waited_for);
        }

        /// \brief Resets all member variables used when preparing and building the graph.
        void reset_graph_helpers()
        {
          children.clear();
          parents.clear();
          visited = false;
          on_stack = false;
          loop_root = false;
          waited_for = false;
          unhealthy_publisher = nullptr;
        }

        /// \brief Convert to a ROS message.
        errorgraph_element_msg_t to_msg() const
        {
          errorgraph_element_msg_t ret;
          ret.stamp = stamp;
          ret.source_node = source_node.to_msg();
          for (const auto& error : errors)
            ret.errors.push_back(error.to_msg());
          return ret;
        }

        /**
         * \brief Returns the element as it is.
         *
         * \return the element as a public element_info_t variant; a topic without the nodes waiting for it.
         */
        element_info_t to_info() const;

        /**
         * \brief Returns the element as find_error_roots() reports it.
         *
         * \return a node once, a topic once per node waiting for it.
         */
        std::vector<element_info_t> to_root_infos() const;
      };

      //}

    private:
      std::vector<std::unique_ptr<element_t>> elements_;
      bool graph_up_to_date_ = false;
      rclcpp::Clock::SharedPtr clock_;
      rclcpp::Time now_; ///< The time \ref prepare_graph() evaluated the elements at, so one query uses one time.

      // returns elements that `by_element` is waiting for
      std::vector<element_t*> find_elements_waited_for(const element_t& by_element);

      element_t* find_node_element_mutable(const node_id_t& node_id);

      /**
       * \brief Returns the element of a topic with exactly this expected publisher.
       *
       * A topic has a separate element for each expected publisher, an unknown one included.
       *
       * \param topic_name Name of the topic.
       * \param expected_publisher Expected publisher of the topic, empty if unknown.
       *
       * \return a raw (non-owning) pointer to the element if found, nullptr otherwise.
       */
      element_t* find_topic_element_mutable(const std::string& topic_name, const std::optional<node_id_t>& expected_publisher);

      void prepare_graph();

      void build_graph();

      /**
       * \brief A depth-first search of the graph used by build_graph() to fill out the whole graph.
       *
       * The primary purpose of this method is to fill out the \ref element_t::parents and \ref element_t::children members to build one part of the graph.
       *
       * The returned vector is the root errors found by this search, which are used by
       * \ref find_dependency_roots() (and, via \ref element_t::loop_root, by \ref find_roots()
       * and \ref find_error_roots() too).
       *
       * \note A loop is only reported for a true back-edge, i.e. reaching an element that is
       * still an ancestor on the current DFS path. Reaching an element that was already fully processed via some other, unrelated path - e.g. a
       * diamond-shaped (reconverging, acyclic) dependency graph - is not a loop and is not reported as one.
       *
       * \param from The starting element of the DFS.
       * \param loop_detected_out If not `nullptr`, it will be set to `true` if a loop was detected during the search, to `false` otherwise.
       *
       * \return a vector of roots found during this search.
       */
      std::vector<const element_t*> DFS(element_t* from, bool* loop_detected_out = nullptr);

      element_t* add_new_element(const std::string& topic_name, const std::optional<node_id_t>& expected_publisher = std::nullopt);

      element_t* add_new_element(const node_id_t& node_id);

      size_t last_element_id = 0;

    public:
      /**
       * \brief Write the graph in Graphviz DOT format.
       * \param os  Output stream to write the DOT representation to.
       */
      void write_dot(std::ostream& os);

      /**
       * \brief Find the root-cause elements blocking the given node.
       *
       * Traverses the dependency graph from the specified node, following "waiting for" edges.
       * A node is returned as a root cause as in find_error_roots(): if it has a problem that nothing it waits for explains,
       * so a healthy node never is. A genuine error of its own makes it a root cause even while it also depends on something
       * else, in which case traversal continues past it to find further root causes down the chain too.
       * A topic is handled as in find_error_roots().
       * If a genuine dependency loop is encountered (see \ref DFS()), every element that is a
       * member of that loop is returned as well, not just one representative -- so a 3-element
       * cycle with no genuine error anywhere in it yields 3 root-cause entries, one per member.
       *
       * \param node_id             The node to trace dependencies for.
       * \param loop_detected_out   If non-null, set to true when a cycle is detected.
       * \return  Copies of root-cause element info as type-safe variants.
       */
      std::vector<element_info_t> find_dependency_roots(const node_id_t& node_id, bool* loop_detected_out = nullptr);

      /**
       * \brief Find all root-cause elements across the entire graph.
       *
       * A node is included if it has a problem (an error, a wait, or it is not reporting) that nothing it waits for explains:
       * it has a genuine error (not only "waiting for", see \ref element_t::is_only_waiting_for()), it is not reporting
       * and waits for nothing, or all it waits for are healthy (no-error, actively-reporting) nodes. A healthy node is never
       * included, even if other elements wait for it (unlike in \ref find_roots()). As with
       * \ref find_roots(), every element that is a member of a genuine dependency loop (no genuine error anywhere in the
       * loop) is included too -- see \ref DFS().
       *
       * A topic that nodes are waiting for is a root if its expected publisher is unknown, not in the graph, or healthy
       * (reporting without errors); it is then returned once per waiting node, attributed to that node (\ref
       * topic_info_t::source_node). If the expected publisher has errors, is waiting for something or is not reporting,
       * the publisher's roots are returned instead.
       *
       * \return  Copies of the elements whose problems are not explained by what they wait for.
       */
      std::vector<element_info_t> find_error_roots();

      /**
       * \brief Takes a snapshot of the whole graph: all elements with the IDs of the elements they are waiting for, which of
       * them are error roots and the roots themselves (as \ref find_error_roots() returns them).
       *
       * \return  The snapshot.
       */
      graph_t get_graph();

      /**
       * \brief Find all root elements (elements that are not exclusively waiting for something else).
       *
       * An element is excluded only if all of its errors are "waiting for" dependencies (see \ref
       * element_t::is_only_waiting_for()); an element with at least one genuine
       * error, or with no dependency at all, is always included. Every element that is a member of
       * a genuine dependency loop (no genuine error anywhere in the loop) is included too,
       * consistent with \ref find_dependency_roots() -- otherwise such a loop would vanish from the
       * result entirely; see \ref DFS() for how a genuine loop is distinguished from mere
       * reconvergence.
       *
       * A topic is handled as in find_error_roots().
       *
       * \return  Copies of root element info as type-safe variants.
       */
      std::vector<element_info_t> find_roots();

      /**
       * \brief Find all leaf elements (elements that nothing else in the graph depends on).
       *
       * An element is a leaf if no other element is waiting for it, i.e. its \c parents list is
       * empty.
       *
       * \return  Copies of leaf element info as type-safe variants.
       */
      std::vector<element_info_t> find_leaves();

      /**
       * \brief Find an element by topic name.
       *
       * Topic elements exist while a node waits for the topic (they are removed when the graph is next queried after
       * that). If nodes expect the topic from different publishers, the topic has one element per expected publisher;
       * the first one is returned.
       *
       * \param topic_name  The topic name to search for.
       * \return  A copy of the element info, or std::nullopt if not found.
       */
      std::optional<element_info_t> find_element(const std::string& topic_name);

      /**
       * \brief Find an element by node ID.
       * \param node_id  The node ID to search for.
       * \return  A copy of the element info, or std::nullopt if not found.
       */
      std::optional<element_info_t> find_element(const node_id_t& node_id);

      /**
       * \brief Add or update an element from a received ROS message.
       *
       * If an element with the same source node already exists, its errors and timestamp
       * are updated. Otherwise, a new element is created and any dependency edges implied
       * by the errors are added to the graph.
       *
       * \param msg  The received ErrorgraphElement message.
       * \return  A copy of the added or updated element info.
       */
      element_info_t add_element_from_msg(const errorgraph_element_msg_t& msg);
    };

  } // namespace errorgraph
} // namespace mrs_lib
