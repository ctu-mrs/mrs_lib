#include <mrs_lib/errorgraph/errorgraph.h>
#include <rclcpp/clock.hpp>
#include <algorithm>

namespace mrs_lib
{
  namespace errorgraph
  {

    std::vector<Errorgraph::element_info_t> Errorgraph::find_dependency_roots(const node_id_t& node_id, bool* loop_detected_out)
    {
      // first, make sure that the elements are connected as the graph
      prepare_graph();
      const auto elem = find_element_mutable(node_id);
      if (elem == nullptr)
        return {};

      const auto raw_roots = DFS(elem, loop_detected_out);
      std::vector<element_info_t> roots;
      roots.reserve(raw_roots.size());
      for (const auto* el : raw_roots)
      {
        const auto infos = el->to_infos();
        roots.insert(std::end(roots), std::begin(infos), std::end(infos));
      }
      return roots;
    }

    std::vector<const Errorgraph::element_t*> Errorgraph::DFS(element_t* from, bool* loop_detected_out)
    {
      std::vector<const element_t*> roots;
      bool loop_detected = false;

      // one stack frame per element currently on the DFS path, together with the elements it
      // waits for and how far through that list we've gotten; this lets us tell "on the current
      // path" (on_stack) apart from "fully processed via some other path" (visited && !on_stack),
      // which a plain visited/unvisited flag cannot distinguish
      struct frame_t
      {
        element_t* elem;
        std::vector<element_t*> prevs;
        size_t next_idx = 0;
      };
      std::vector<frame_t> stack;

      const auto push_frame = [&](element_t* elem) {
        elem->visited = true;
        elem->on_stack = true;

        // a topic is a root if it does not wait for its expected publisher, a node if it has a problem that nothing it waits for
        // explains (a genuine error of its own is a root even while the node also waits for something else, and the walk continues
        // past it); every member of a genuine dependency loop is also added as a root below (and marked via \ref
        // element_t::loop_root), so that a pure wait-cycle with no genuine error anywhere in it doesn't vanish from the output either
        auto waited_for = find_elements_waited_for(*elem);
        if (elem->type == element_t::type_t::topic ? !elem->is_only_waiting_for() : has_unexplained_problem(*elem, waited_for))
          roots.push_back(elem);

        stack.push_back(frame_t{elem, std::move(waited_for), 0});
      };

      push_frame(from);

      while (!stack.empty())
      {
        auto& frame = stack.back();
        if (frame.next_idx < frame.prevs.size())
        {
          element_t* const el = frame.prevs[frame.next_idx++];

          // create the both-sided connection
          el->parents.push_back(frame.elem);
          frame.elem->children.push_back(el);

          if (el->on_stack)
          {
            // el is an ancestor on the current path -- a genuine back-edge, i.e. a real loop.
            // everything from el's frame to the top of the stack is exactly the cycle's
            // membership (el -> ... -> frame.elem -> el), so mark all of it, not just el
            const auto cycle_start = std::find_if(stack.begin(), stack.end(), [el](const frame_t& f) { return f.elem == el; });
            for (auto it = cycle_start; it != stack.end(); ++it)
            {
              if (!it->elem->loop_root)
              {
                it->elem->loop_root = true;
                roots.push_back(it->elem);
              }
            }
            loop_detected = true;
          } else if (!el->visited)
          {
            push_frame(el);
          }
          // else: el was already fully processed via some other, unrelated path (e.g. a diamond-
          // shaped dependency graph) -- that's reconvergence, not a cycle, so skip it
        } else
        {
          frame.elem->on_stack = false;
          stack.pop_back();
        }
      }

      if (loop_detected_out != nullptr)
        *loop_detected_out = loop_detected;
      return roots;
    }

    void Errorgraph::build_graph()
    {
      // first, make sure that the elements are connected as the graph
      // and all helper member variables are reset
      prepare_graph();
      auto last_unvisited = std::begin(elements_);
      while (last_unvisited != std::end(elements_))
      {
        const auto elem = last_unvisited->get();
        if (!elem->visited)
          DFS(elem);
        last_unvisited++;
      }
      graph_up_to_date_ = true;
    }

    bool Errorgraph::has_unexplained_problem(const element_t& node, const std::vector<element_t*>& waited_for)
    {
      // a healthy node has no problem
      if (node.is_no_error())
        return false;

      // a problem of its own (not only waits)
      if (!node.is_only_waiting_for())
        return true;

      // only waits: unexplained if nothing it waits for explains the wait (a topic or a node with a problem would)
      const auto explains_wait = [](const element_t* child) { return child->type == element_t::type_t::topic || !child->is_no_error(); };
      return std::none_of(waited_for.begin(), waited_for.end(), explains_wait);
    }

    bool Errorgraph::is_error_root(const element_t& element)
    {
      // a topic is a root when someone waits for it and its expected publisher is not unhealthy (see element_t::unhealthy_publisher),
      // or when it is in a loop
      if (element.type == element_t::type_t::topic)
        return !element.parents.empty() && (!element.is_only_waiting_for() || element.loop_root);

      // a node in a loop of waits, or with a problem that nothing it waits for explains (so a healthy node is never a root)
      return element.loop_root || has_unexplained_problem(element, element.children);
    }

    std::vector<Errorgraph::element_info_t> Errorgraph::find_error_roots()
    {
      build_graph();
      std::vector<element_info_t> roots;
      for (const auto& el_ptr : elements_)
      {
        if (is_error_root(*el_ptr))
        {
          const auto infos = el_ptr->to_infos();
          roots.insert(std::end(roots), std::begin(infos), std::end(infos));
        }
      }
      return roots;
    }

    Errorgraph::graph_t Errorgraph::get_graph()
    {
      build_graph();
      graph_t graph;
      graph.stamp = now_;
      graph.elements.reserve(elements_.size());
      for (const auto& el_ptr : elements_)
      {
        graph_element_t element{el_ptr->element_id, el_ptr->to_info(), {}, is_error_root(*el_ptr)};
        for (const auto* child : el_ptr->children)
          element.waiting_for.push_back(child->element_id);
        if (element.error_root)
        {
          const auto infos = el_ptr->to_infos();
          graph.error_roots.insert(std::end(graph.error_roots), std::begin(infos), std::end(infos));
        }
        graph.elements.push_back(std::move(element));
      }
      return graph;
    }

    mrs_msgs::msg::Errorgraph Errorgraph::graph_t::to_msg() const
    {
      using graph_element_msg_t = mrs_msgs::msg::ErrorgraphGraphElement;
      mrs_msgs::msg::Errorgraph ret;
      ret.stamp = stamp;
      ret.elements.reserve(elements.size());
      for (const auto& element : elements)
      {
        graph_element_msg_t msg;
        msg.id = element.id;
        if (const auto* node = std::get_if<node_info_t>(&element.info))
        {
          msg.type = graph_element_msg_t::TYPE_NODE;
          msg.source_node = node->source_node.to_msg();
          msg.stamp = node->stamp;
          msg.not_reporting = node->not_reporting;
          for (const auto& error : node->errors)
            msg.errors.push_back(error.to_msg());
        } else
        {
          const auto& topic = std::get<topic_info_t>(element.info);
          msg.type = graph_element_msg_t::TYPE_TOPIC;
          msg.topic_name = topic.topic_name;
          msg.expected_publisher = topic.expected_publisher.to_msg();
        }
        msg.waiting_for.assign(element.waiting_for.begin(), element.waiting_for.end());
        msg.error_root = element.error_root;
        ret.elements.push_back(std::move(msg));
      }
      return ret;
    }

    std::vector<Errorgraph::element_info_t> Errorgraph::find_roots()
    {
      build_graph();
      std::vector<element_info_t> roots;
      for (const auto& el_ptr : elements_)
      {
        if (!el_ptr->is_only_waiting_for() || el_ptr->loop_root)
        {
          const auto infos = el_ptr->to_infos();
          roots.insert(std::end(roots), std::begin(infos), std::end(infos));
        }
      }
      return roots;
    }

    std::vector<Errorgraph::element_info_t> Errorgraph::find_leaves()
    {
      build_graph(); // Ensures parent/child relationships are built
      std::vector<element_info_t> leaves;
      for (const auto& el_ptr : elements_)
      {
        // A leaf has no parents, i.e. no one else in the graph waits for it
        if (el_ptr->parents.empty())
          leaves.push_back(el_ptr->to_info());
      }
      return leaves;
    }

    std::vector<Errorgraph::element_t*> Errorgraph::find_elements_waited_for(const element_t& by_element)
    {
      std::vector<element_t*> waited_for_elements;

      // a topic is waiting for its expected publisher only if that publisher is not healthy, see element_t::unhealthy_publisher
      if (by_element.unhealthy_publisher != nullptr)
        waited_for_elements.push_back(by_element.unhealthy_publisher);

      const auto waited_for_node_ids = by_element.waited_for_nodes();
      for (const auto& node_id_ptr : waited_for_node_ids)
      {
        element_t* const previous_el = find_element_mutable(*node_id_ptr);
        // if the element was found, add it to the list
        if (previous_el != nullptr)
          waited_for_elements.push_back(previous_el);
      }

      for (const auto& error : by_element.errors)
      {
        if (!error.is_waiting_for_topic())
          continue;
        element_t* const previous_el = find_topic_element_mutable(error.waited_for_topic.value(), error.expected_publisher.value_or(node_id_t{}));
        // if the element was found, add it to the list
        if (previous_el != nullptr)
          waited_for_elements.push_back(previous_el);
      }

      return waited_for_elements;
    }

    Errorgraph::element_t* Errorgraph::find_element_mutable(const std::string& topic_name)
    {
      const auto elem_it = std::ranges::find_if(
          elements_, [&topic_name](const auto& el_ptr) { return el_ptr->type == element_t::type_t::topic && el_ptr->topic_name == topic_name; });
      if (elem_it == std::end(elements_))
        return nullptr;
      else
        return elem_it->get();
    }

    Errorgraph::element_t* Errorgraph::find_topic_element_mutable(const std::string& topic_name, const node_id_t& expected_publisher)
    {
      const auto elem_it = std::ranges::find_if(elements_, [&topic_name, &expected_publisher](const auto& el_ptr) {
        return el_ptr->type == element_t::type_t::topic && el_ptr->topic_name == topic_name && el_ptr->expected_publisher == expected_publisher;
      });
      if (elem_it == std::end(elements_))
        return nullptr;
      else
        return elem_it->get();
    }

    Errorgraph::element_t* Errorgraph::find_element_mutable(const node_id_t& node_id)
    {
      // only match node elements, a topic element has no source node
      const auto elem_it =
          std::ranges::find_if(elements_, [&node_id](const auto& el_ptr) { return el_ptr->type == element_t::type_t::node && el_ptr->source_node == node_id; });
      if (elem_it == std::end(elements_))
        return nullptr;
      else
        return elem_it->get();
    }

    std::optional<Errorgraph::element_info_t> Errorgraph::find_element(const std::string& topic_name)
    {
      auto* elem = find_element_mutable(topic_name);
      if (elem == nullptr)
        return std::nullopt;
      elem->update_not_reporting(clock_->now());
      return elem->to_info();
    }

    std::optional<Errorgraph::element_info_t> Errorgraph::find_element(const node_id_t& node_id)
    {
      auto* elem = find_element_mutable(node_id);
      if (elem == nullptr)
        return std::nullopt;
      elem->update_not_reporting(clock_->now());
      return elem->to_info();
    }

    void Errorgraph::prepare_graph()
    {
      for (const auto& el_ptr : elements_)
      {
        el_ptr->children.clear();
        el_ptr->parents.clear();
        el_ptr->visited = false;
        el_ptr->on_stack = false;
        el_ptr->loop_root = false;
        el_ptr->waited_for = false;
        el_ptr->unhealthy_publisher = nullptr;
      }

      // use this old-school iteration to not iterate
      // over new elements that may possibly be created
      // within the loop
      const int n_elements = elements_.size();
      for (int it = 0; it < n_elements; it++)
      {
        element_t* const el_ptr = elements_.at(it).get();

        // initialize all nodes this node is waiting for if they do not exist
        for (const auto& node_id_ptr : el_ptr->waited_for_nodes())
        {
          const element_t* previous_el = find_element_mutable(*node_id_ptr);
          // if the element was not found, it may have not reported yet, initialize it
          if (previous_el == nullptr)
            add_new_element(*node_id_ptr);
        }

        // initialize all topics this node is waiting for if they do not exist, one per topic and expected publisher
        for (const auto& error : el_ptr->errors)
        {
          if (!error.is_waiting_for_topic())
            continue;
          const auto& topic_name = error.waited_for_topic.value();
          const node_id_t expected_publisher = error.expected_publisher.value_or(node_id_t{});
          element_t* topic_el = find_topic_element_mutable(topic_name, expected_publisher);
          if (topic_el == nullptr)
            topic_el = add_new_element(topic_name, expected_publisher);
          topic_el->waited_for = true;
        }
      }

      // remove topics nobody waits for any more, e.g. after a node got the topic or now expects it from another publisher
      // (a topic has one element per expected publisher, see find_topic_element_mutable()); nothing points to them, the
      // graph links were cleared above
      std::erase_if(elements_, [](const auto& el_ptr) { return el_ptr->type == element_t::type_t::topic && !el_ptr->waited_for; });

      // evaluate all elements at one time, so that a node cannot stop reporting in the middle of a query
      now_ = clock_->now();
      for (const auto& el_ptr : elements_)
        el_ptr->update_not_reporting(now_);

      // link each topic that someone waits for to its expected publisher if the publisher is not healthy; if the
      // publisher is healthy, unknown or not in the graph, it isn't the cause of the missing topic, so the topic itself
      // stays the root
      for (const auto& el_ptr : elements_)
      {
        if (el_ptr->type != element_t::type_t::topic || el_ptr->expected_publisher == node_id_t{})
          continue;
        element_t* const publisher_el = find_element_mutable(el_ptr->expected_publisher);
        if (publisher_el != nullptr && !publisher_el->is_no_error())
          el_ptr->unhealthy_publisher = publisher_el;
      }
      graph_up_to_date_ = false;
    }

    Errorgraph::element_t* Errorgraph::add_new_element(const std::string& topic_name, const node_id_t& node_id)
    {
      auto new_element_ptr = std::make_unique<element_t>(last_element_id++, topic_name, node_id, clock_);
      element_t* element = new_element_ptr.get();
      elements_.push_back(std::move(new_element_ptr));
      return element;
    }

    Errorgraph::element_t* Errorgraph::add_new_element(const node_id_t& node_id)
    {
      auto new_element_ptr = std::make_unique<element_t>(last_element_id++, node_id, clock_);
      element_t* element = new_element_ptr.get();
      elements_.push_back(std::move(new_element_ptr));
      return element;
    }

    Errorgraph::element_info_t Errorgraph::add_element_from_msg(const errorgraph_element_msg_t& msg)
    {
      const node_id_t& source_node_id = node_id_t::from_msg(msg.source_node);
      element_t* element = find_element_mutable(source_node_id);
      // if this element doesn't exist yet, construct it
      if (element == nullptr)
        element = add_new_element(source_node_id);

      element->stamp = msg.stamp;
      element->errors.clear();
      for (const auto& error_msg : msg.errors)
        element->errors.emplace_back(error_msg);

      element->update_not_reporting(clock_->now());
      graph_up_to_date_ = false;
      return element->to_info();
    }

    Errorgraph::element_info_t Errorgraph::element_t::to_info() const
    {
      if (type == type_t::topic)
        return topic_info_t{topic_name, node_id_t{}, expected_publisher, stamp, false};
      else
        return node_info_t{source_node, errors, stamp, is_not_reporting()};
    }

    std::vector<Errorgraph::element_info_t> Errorgraph::element_t::to_infos() const
    {
      if (type != type_t::topic)
        return {to_info()};

      // a topic never reports by itself; attribute it to each node waiting for it
      std::vector<element_info_t> ret;
      ret.reserve(parents.size());
      for (const auto* parent : parents)
        ret.push_back(topic_info_t{topic_name, parent->source_node, expected_publisher, parent->stamp, parent->is_not_reporting()});
      return ret;
    }

    errorgraph_element_msg_t Errorgraph::node_info_t::to_msg() const
    {
      errorgraph_element_msg_t ret;
      ret.stamp = stamp;
      ret.source_node = source_node.to_msg();
      for (const auto& error : errors)
        ret.errors.push_back(error.to_msg());
      return ret;
    }

    errorgraph_element_msg_t Errorgraph::topic_info_t::to_msg() const
    {
      errorgraph_element_msg_t ret;
      ret.stamp = stamp;
      ret.source_node = source_node.to_msg();

      errorgraph_error_msg_t topic_error;
      topic_error.stamp = stamp;
      topic_error.type = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC;
      topic_error.waited_for_topic = topic_name;
      topic_error.expected_publisher = expected_publisher.to_msg();
      ret.errors.push_back(topic_error);
      return ret;
    }

    void Errorgraph::write_dot(std::ostream& os)
    {
      build_graph();

      const auto now = clock_->now();
      os << "digraph G\n{\n";
      for (const auto& element : elements_)
      {
        // define the element itself
        os << "  " << element->element_id << " [label=<<B><U>";

        // use either the node ID or the topic name as the element label
        // based on its type
        switch (element->type)
        {
        case element_t::type_t::topic:
          os << element->topic_name;
          break;
        case element_t::type_t::node:
          os << element->source_node;
          break;
        }
        os << "</U></B><BR/>";

        // add more info about the element (topics never actively "report", so staleness is only
        // meaningful for node elements -- see element_t::is_not_reporting())
        if (element->type == element_t::type_t::node)
        {
          if (element->is_not_reporting())
            os << "not reporting";
          else
            os << "age: " << (now - element->stamp).seconds() << "s";
        } else if (element->expected_publisher != node_id_t{})
        {
          os << "expected from " << element->expected_publisher;
        }
        for (const auto& error : element->errors)
        {
          if (error.is_waiting_for())
            continue;
          os << "<BR/>" << error.description;
        }
        os << ">";

        // draw a shape of the element based on its type
        // for topics, use a diamond shape
        if (element->type == element_t::type_t::topic)
          os << " shape=diamond";
        // if it is root, mark it with a box shape
        else if (element->children.empty())
          os << " shape=box";
        // otherwise, it's just a normal node, so leave the default shape

        // if the node has errors or has not reported yet, mark it with a red color
        if (!element->is_no_error())
          os << " color=red";

        // if the node is not reporting, draw it dashed
        if (element->is_not_reporting())
          os << " style=dashed";

        os << "];\n";

        // define connections to all children
        for (const auto& child : element->children)
          os << "  " << element->element_id << " -> " << child->element_id << "[label=\"waiting for\"];\n";
      }
      os << "}";
    }
  } // namespace errorgraph
} // namespace mrs_lib
