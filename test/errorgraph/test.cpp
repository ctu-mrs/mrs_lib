#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sstream>

#include <mrs_lib/errorgraph/errorgraph.h>

using namespace mrs_lib::errorgraph;

class ErrorgraphTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    graph_ = std::make_unique<Errorgraph>(clock_);
  }

  // Helper to create a simple errorgraph element message; each error is its type and its text: the description of a
  // general error, the topic of a "waiting for topic" or "node.component" of a "waiting for node"
  errorgraph_element_msg_t create_element_msg(const std::string& node, const std::string& component,
                                              const std::vector<std::pair<uint8_t, std::string>>& error_types = {})
  {
    errorgraph_element_msg_t msg;
    msg.stamp = clock_->now();
    msg.source_node.node = node;
    msg.source_node.component = component;

    for (const auto& [error_type, waited_for] : error_types)
    {
      errorgraph_error_msg_t error_msg;
      error_msg.stamp = clock_->now();
      error_msg.type = error_type;

      if (error_type == errorgraph_error_msg_t::TYPE_GENERAL)
      {
        error_msg.description = waited_for;
      } else if (error_type == errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE && !waited_for.empty())
      {
        // Parse waited_for as "node.component"
        size_t pos = waited_for.find('.');
        if (pos != std::string::npos)
        {
          error_msg.waited_for_node.node = waited_for.substr(0, pos);
          error_msg.waited_for_node.component = waited_for.substr(pos + 1);
        }
      } else if (error_type == errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC && !waited_for.empty())
      {
        error_msg.waited_for_topic = waited_for;
      }

      msg.errors.push_back(error_msg);
    }

    return msg;
  }

  // Helper for a single "waiting for topic, expected from a given publisher" message.
  errorgraph_element_msg_t create_waiting_for_topic_msg(const std::string& node, const std::string& component, const std::string& topic,
                                                        const std::string& expected_publisher_node, const std::string& expected_publisher_comp)
  {
    errorgraph_element_msg_t msg;
    msg.stamp = clock_->now();
    msg.source_node.node = node;
    msg.source_node.component = component;

    errorgraph_error_msg_t error_msg;
    error_msg.stamp = clock_->now();
    error_msg.type = errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC;
    error_msg.waited_for_topic = topic;
    error_msg.expected_publisher.node = expected_publisher_node;
    error_msg.expected_publisher.component = expected_publisher_comp;
    msg.errors.push_back(error_msg);

    return msg;
  }

  rclcpp::Clock::SharedPtr clock_;
  std::unique_ptr<Errorgraph> graph_;
};

/* TEST: find_error_roots with empty graph //{ */

TEST_F(ErrorgraphTest, find_error_roots_empty_graph)
{
  auto roots = graph_->find_error_roots();
  EXPECT_TRUE(roots.empty());
}

//}

/* TEST: find_error_roots with single node no error //{ */

TEST_F(ErrorgraphTest, find_error_roots_single_node_no_error)
{
  // Add a node with no errors
  auto msg = create_element_msg("test_node", "test_component", {});
  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_error_roots();
  EXPECT_TRUE(roots.empty());
}

//}

/* TEST: find_error_roots with single node having error //{ */

TEST_F(ErrorgraphTest, find_error_roots_single_node_with_error)
{
  // Add a node with an actual error
  auto msg = create_element_msg("test_node", "test_component", {{errorgraph_error_msg_t::TYPE_GENERAL, "CUSTOM_ERROR"}});
  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_error_roots();
  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "test_node");
  EXPECT_EQ(info.source_node.component, "test_component");
}

//}

/* TEST: find_error_roots with multiple error roots //{ */

TEST_F(ErrorgraphTest, find_error_roots_multiple_error_roots)
{
  // Add multiple nodes with errors (none waiting for others)
  auto msg1 = create_element_msg("node1", "component1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR_TYPE_A"}});
  auto msg2 = create_element_msg("node2", "component2", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR_TYPE_B"}});
  auto msg3 = create_element_msg("node3", "component3", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR_TYPE_C"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  auto roots = graph_->find_error_roots();
  EXPECT_EQ(roots.size(), 3);
}

//}

/* TEST: find_error_roots with node waiting for another node //{ */

TEST_F(ErrorgraphTest, find_error_roots_node_waiting_for_dependency)
{
  // Node2 is waiting for Node1
  auto msg1 = create_element_msg("node1", "component1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR_TYPE_A"}});
  auto msg2 = create_element_msg("node2", "component2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.component1"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);

  auto roots = graph_->find_error_roots();

  // Node2 should NOT be a root because it's waiting for node1
  // Node1 should be a root because it has an error and isn't waiting for anything
  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node1");
  EXPECT_EQ(info.source_node.component, "component1");
}

//}

/* TEST: find_error_roots excludes no-error nodes //{ */

TEST_F(ErrorgraphTest, find_error_roots_excludes_no_error_nodes)
{
  // Mix of nodes: some with errors, some without
  auto msg1 = create_element_msg("node_error", "component1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR_TYPE_A"}});
  auto msg2 = create_element_msg("node_ok", "component2", {});
  auto msg3 = create_element_msg("node_error2", "component3", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR_TYPE_B"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  auto roots = graph_->find_error_roots();

  // Only nodes with errors should be roots (node_ok should be excluded)
  EXPECT_EQ(roots.size(), 2);

  bool found_node_error = false;
  bool found_node_error2 = false;
  bool found_node_ok = false;

  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "node_error")
      found_node_error = true;
    if (info.source_node.node == "node_ok")
      found_node_ok = true;
    if (info.source_node.node == "node_error2")
      found_node_error2 = true;
  }

  EXPECT_TRUE(found_node_error);
  EXPECT_TRUE(found_node_error2);
  EXPECT_FALSE(found_node_ok);
}

//}

/* TEST: find_error_roots chain of dependencies //{ */

TEST_F(ErrorgraphTest, find_error_roots_chain_of_dependencies)
{
  // Chain: node3 -> node2 -> node1 (where -> means "waiting for")
  // node1 has error, node2 waits for node1, node3 waits for node2
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ROOT_ERROR"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});
  auto msg3 = create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  auto roots = graph_->find_error_roots();

  // Only node1 should be an error root because it has error and isn't waiting
  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node1");
}

//}

/* TEST: find_error_roots with waiting node and no-error at dependency root //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_with_no_error_dependency)
{
  // node2 is waiting for node1, but node1 reports no errors: nothing node2 waits for explains the wait, so node2 is the root (a healthy
  // node is never a root, like a healthy expected publisher of a topic)
  auto msg1 = create_element_msg("node1", "comp1", {});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);

  auto roots = graph_->find_error_roots();

  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node2");
}

//}

/* TEST: find_error_roots with waiting node, one healthy and one broken dependency //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_healthy_and_broken_reports_broken)
{
  // the broken node explains the wait, so it is the only root
  graph_->add_element_from_msg(create_element_msg("healthy", "comp", {}));
  graph_->add_element_from_msg(create_element_msg("broken", "comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "BROKEN"}}));
  graph_->add_element_from_msg(create_element_msg(
      "waiter", "comp", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "healthy.comp"}, {errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "broken.comp"}}));

  auto roots = graph_->find_error_roots();

  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "broken");
}

//}

/* TEST: find_error_roots with a chain ending at a healthy node //{ */

TEST_F(ErrorgraphTest, find_error_roots_chain_ending_at_healthy_node_reports_last_waiter)
{
  // node3 -> node2 -> healthy node1: node2's wait is not explained, node3's is (by node2)
  graph_->add_element_from_msg(create_element_msg("node1", "comp1", {}));
  graph_->add_element_from_msg(create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}}));
  graph_->add_element_from_msg(create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}}));

  auto roots = graph_->find_error_roots();

  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node2");
}

//}

/* TEST: find_error_roots with a not reporting node waiting for a healthy node //{ */

TEST_F(ErrorgraphTest, find_error_roots_not_reporting_waiter_of_healthy_node_is_root)
{
  graph_->add_element_from_msg(create_element_msg("healthy", "comp", {}));
  auto waiter_msg = create_element_msg("waiter", "comp", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "healthy.comp"}});
  waiter_msg.stamp = rclcpp::Time(static_cast<uint64_t>(0), RCL_ROS_TIME); // long ago
  graph_->add_element_from_msg(waiter_msg);

  auto roots = graph_->find_error_roots();

  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "waiter");
  EXPECT_TRUE(info.not_reporting);
}

//}

/* TEST: find_error_roots with multiple errors on same node //{ */

TEST_F(ErrorgraphTest, find_error_roots_multiple_errors_same_node)
{
  // Node with both a waiting-for error and a regular error
  errorgraph_element_msg_t msg = create_element_msg("multi_error_node", "component");

  errorgraph_error_msg_t wait_error;
  wait_error.stamp = clock_->now();
  wait_error.type = errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
  wait_error.waited_for_node.node = "other_node";
  wait_error.waited_for_node.component = "other_comp";
  msg.errors.push_back(wait_error);

  errorgraph_error_msg_t regular_error;
  regular_error.stamp = clock_->now();
  regular_error.type = errorgraph_error_msg_t::TYPE_GENERAL;
  regular_error.description = "REGULAR_ERROR";
  msg.errors.push_back(regular_error);

  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_error_roots();

  // "other_node" becomes a root because it doesn't exist (not reporting).
  // "multi_error_node" is ALSO a root: it carries a genuine REGULAR_ERROR alongside its
  // waiting-for entry, so it must not be excluded just because it is also waiting for something.
  ASSERT_EQ(roots.size(), 2);
  bool found_other_node = false;
  bool found_multi_error_node = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "other_node" && info.source_node.component == "other_comp")
      found_other_node = true;
    if (info.source_node.node == "multi_error_node" && info.source_node.component == "component")
      found_multi_error_node = true;
  }
  EXPECT_TRUE(found_other_node);
  EXPECT_TRUE(found_multi_error_node);
}

//}

/* TEST: find_error_roots with node waiting for topic //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic)
{
  // Node is waiting for a topic, no expected publisher
  auto msg = create_element_msg("waiting_node", "component", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC, "/some/topic"}});
  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_error_roots();

  // The waiting node should NOT be an error root (it's waiting).
  // The topic element should be a root because someone depends on it, attributed to the waiting node.
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::topic_info_t>(roots[0]));
  const auto& topic = std::get<Errorgraph::topic_info_t>(roots[0]);
  EXPECT_EQ(topic.topic_name, "/some/topic");
  EXPECT_EQ(topic.source_node.node, "waiting_node");
  EXPECT_EQ(topic.source_node.component, "component");
  EXPECT_FALSE(topic.expected_publisher.has_value());
}

//}

/* TEST: find_error_roots attributes a waiting-for-topic root to the waiting node, not the expected publisher //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic_attributes_to_waiting_node)
{
  // "publisher_node.publisher_comp" is alive and healthy, reporting for real.
  auto publisher_msg = create_element_msg("publisher_node", "publisher_comp", {});
  graph_->add_element_from_msg(publisher_msg);

  // "waiting_node" is waiting for a topic expected from that same healthy publisher --
  // the publisher is fine, it just isn't producing this one specific topic.
  auto msg = create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp");
  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_error_roots();

  // Named as expected_publisher only -- the publisher must not become its own root.
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::topic_info_t>(roots[0]));
  const auto& topic = std::get<Errorgraph::topic_info_t>(roots[0]);
  EXPECT_EQ(topic.topic_name, "/some/topic");
  // Attributed to the waiting node, not the publisher, who never reported this.
  EXPECT_EQ(topic.source_node.node, "waiting_node");
  EXPECT_EQ(topic.source_node.component, "component");
  // The expected publisher must still be correct inside the error itself.
  const auto out_msg = topic.to_msg();
  ASSERT_EQ(out_msg.errors.size(), 1);
  EXPECT_EQ(out_msg.errors[0].expected_publisher.node, "publisher_node");
  EXPECT_EQ(out_msg.errors[0].expected_publisher.component, "publisher_comp");
}

//}

/* TEST: find_error_roots reports a broken expected publisher instead of the topic waiting for it //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic_with_unhealthy_publisher_reports_publisher)
{
  // Unlike the sibling test above, the publisher itself has a real error here.
  auto publisher_msg = create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "PUBLISHER_IS_BROKEN"}});
  graph_->add_element_from_msg(publisher_msg);

  // "waiting_node" is waiting for a topic expected from that broken publisher.
  auto msg = create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp");
  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_error_roots();

  // The missing topic is caused by the broken publisher, so only the publisher's error is the root.
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(roots[0]));
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "publisher_node");
  EXPECT_EQ(info.source_node.component, "publisher_comp");
  ASSERT_EQ(info.errors.size(), 1);
  EXPECT_EQ(info.errors[0].description, "PUBLISHER_IS_BROKEN");
}

//}

/* TEST: find_error_roots follows a stuck expected publisher to its own root //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic_with_stuck_publisher_reports_publishers_root)
{
  // waiting_node -> /some/topic (expected from publisher_node) -> publisher_node -> broken_node
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp"));
  graph_->add_element_from_msg(
      create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "broken_node.broken_comp"}}));
  graph_->add_element_from_msg(create_element_msg("broken_node", "broken_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "BROKEN"}}));

  auto roots = graph_->find_error_roots();

  // Only the end of the chain is the root -- neither the topic nor the stuck publisher.
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(roots[0]));
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "broken_node");
  EXPECT_EQ(info.source_node.component, "broken_comp");

  // The same chain traced from the waiting node.
  auto dependency_roots = graph_->find_dependency_roots(node_id_t{"waiting_node", "component"});
  ASSERT_EQ(dependency_roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(dependency_roots[0]));
  EXPECT_EQ(std::get<Errorgraph::node_info_t>(dependency_roots[0]).source_node.node, "broken_node");
}

//}

/* TEST: find_error_roots follows a chain of topics to the last missing topic //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic_chain_reports_last_topic)
{
  // waiting_node -> /first/topic (from middle_node) -> middle_node -> /second/topic (from source_node, healthy)
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/first/topic", "middle_node", "middle_comp"));
  graph_->add_element_from_msg(create_waiting_for_topic_msg("middle_node", "middle_comp", "/second/topic", "source_node", "source_comp"));
  graph_->add_element_from_msg(create_element_msg("source_node", "source_comp", {}));

  auto roots = graph_->find_error_roots();

  // The healthy source_node doesn't publish /second/topic: that topic, attributed to middle_node, is the only root.
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::topic_info_t>(roots[0]));
  const auto& topic = std::get<Errorgraph::topic_info_t>(roots[0]);
  EXPECT_EQ(topic.topic_name, "/second/topic");
  EXPECT_EQ(topic.source_node.node, "middle_node");
  EXPECT_EQ(topic.source_node.component, "middle_comp");
  EXPECT_EQ(topic.expected_publisher.value_or(node_id_t{}).node, "source_node");
  EXPECT_EQ(topic.expected_publisher.value_or(node_id_t{}).component, "source_comp");
}

//}

/* TEST: nodes expecting the same topic from different publishers are each linked to their own publisher //{ */

TEST_F(ErrorgraphTest, find_error_roots_same_topic_different_expected_publishers)
{
  // waiter_b expects /t from nobody in particular; waiter_a expects it from publisher_node, which waits for broken_node.
  // waiter_b reports first, so the order can't decide the expected publisher.
  graph_->add_element_from_msg(create_element_msg("waiter_b", "comp_b", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC, "/t"}}));
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiter_a", "comp_a", "/t", "publisher_node", "publisher_comp"));
  graph_->add_element_from_msg(
      create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "broken_node.broken_comp"}}));
  graph_->add_element_from_msg(create_element_msg("broken_node", "broken_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "BROKEN"}}));

  // waiter_a is blocked by broken_node
  auto dependency_roots = graph_->find_dependency_roots(node_id_t{"waiter_a", "comp_a"});
  ASSERT_EQ(dependency_roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(dependency_roots[0]));
  EXPECT_EQ(std::get<Errorgraph::node_info_t>(dependency_roots[0]).source_node.node, "broken_node");

  // overall: broken_node, and /t attributed to waiter_b only
  auto roots = graph_->find_error_roots();
  ASSERT_EQ(roots.size(), 2);
  bool found_broken = false, found_topic_b = false;
  for (const auto& root : roots)
  {
    if (std::holds_alternative<Errorgraph::node_info_t>(root))
    {
      found_broken = std::get<Errorgraph::node_info_t>(root).source_node.node == "broken_node";
    } else
    {
      const auto& topic = std::get<Errorgraph::topic_info_t>(root);
      EXPECT_EQ(topic.source_node.node, "waiter_b");
      found_topic_b = true;
    }
  }
  EXPECT_TRUE(found_broken);
  EXPECT_TRUE(found_topic_b);
}

//}

/* TEST: a wait with an unknown expected publisher isn't linked to a known one, whatever the order //{ */

TEST_F(ErrorgraphTest, find_error_roots_unknown_expected_publisher_reported_last)
{
  // as above, but waiter_a reports first: waiter_b must not be linked to waiter_a's /t element (expected from publisher_node)
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiter_a", "comp_a", "/t", "publisher_node", "publisher_comp"));
  graph_->add_element_from_msg(create_element_msg("waiter_b", "comp_b", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC, "/t"}}));
  graph_->add_element_from_msg(
      create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "broken_node.broken_comp"}}));
  graph_->add_element_from_msg(create_element_msg("broken_node", "broken_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "BROKEN"}}));

  // overall: broken_node, and /t attributed to waiter_b only
  auto roots = graph_->find_error_roots();
  ASSERT_EQ(roots.size(), 2);
  bool found_broken = false, found_topic_b = false;
  for (const auto& root : roots)
  {
    if (std::holds_alternative<Errorgraph::node_info_t>(root))
    {
      found_broken = std::get<Errorgraph::node_info_t>(root).source_node.node == "broken_node";
    } else
    {
      const auto& topic = std::get<Errorgraph::topic_info_t>(root);
      EXPECT_EQ(topic.source_node.node, "waiter_b");
      EXPECT_FALSE(topic.expected_publisher.has_value());
      found_topic_b = true;
    }
  }
  EXPECT_TRUE(found_broken);
  EXPECT_TRUE(found_topic_b);
}

//}

/* TEST: a topic nobody waits for any more doesn't link to its expected publisher //{ */

TEST_F(ErrorgraphTest, topic_no_longer_waited_for_is_not_linked_to_publisher)
{
  graph_->add_element_from_msg(create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "PUBLISHER_IS_BROKEN"}}));
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp"));
  graph_->find_error_roots();

  // the waiting node gets the topic
  graph_->add_element_from_msg(create_element_msg("waiting_node", "component", {}));

  // nobody waits for the publisher any more, so it is a leaf again
  auto leaves = graph_->find_leaves();
  bool publisher_is_leaf = false;
  for (const auto& leaf : leaves)
    if (std::holds_alternative<Errorgraph::node_info_t>(leaf) && std::get<Errorgraph::node_info_t>(leaf).source_node.node == "publisher_node")
      publisher_is_leaf = true;
  EXPECT_TRUE(publisher_is_leaf);

  // and the publisher's own error is the only root
  auto roots = graph_->find_error_roots();
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(roots[0]));
  EXPECT_EQ(std::get<Errorgraph::node_info_t>(roots[0]).source_node.node, "publisher_node");

  // the topic itself is gone
  EXPECT_FALSE(graph_->find_element("/some/topic").has_value());
  std::ostringstream oss;
  graph_->write_dot(oss);
  EXPECT_EQ(oss.str().find("/some/topic"), std::string::npos);
}

//}

/* TEST: a node expecting a topic from another publisher leaves only the new topic element //{ */

TEST_F(ErrorgraphTest, topic_expected_publisher_change_replaces_topic_element)
{
  graph_->add_element_from_msg(create_element_msg("old_publisher", "comp", {}));
  graph_->add_element_from_msg(create_element_msg("new_publisher", "comp", {}));
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "old_publisher", "comp"));
  graph_->find_error_roots();

  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "new_publisher", "comp"));
  auto roots = graph_->find_error_roots();

  // one root, from the new publisher
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::topic_info_t>(roots[0]));
  EXPECT_EQ(std::get<Errorgraph::topic_info_t>(roots[0]).expected_publisher.value_or(node_id_t{}).node, "new_publisher");

  // and the only topic element left is the new one
  auto topic_elem = graph_->find_element("/some/topic");
  ASSERT_TRUE(topic_elem.has_value());
  EXPECT_EQ(std::get<Errorgraph::topic_info_t>(topic_elem.value()).expected_publisher.value_or(node_id_t{}).node, "new_publisher");
  const auto leaves = graph_->find_leaves();
  for (const auto& leaf : leaves)
    EXPECT_FALSE(std::holds_alternative<Errorgraph::topic_info_t>(leaf));
}

//}

/* TEST: find_error_roots reports an expected publisher that stopped reporting //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic_with_not_reporting_publisher_reports_publisher)
{
  auto publisher_msg = create_element_msg("publisher_node", "publisher_comp", {});
  publisher_msg.stamp = rclcpp::Time(static_cast<uint64_t>(0), RCL_ROS_TIME); // long ago
  graph_->add_element_from_msg(publisher_msg);
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp"));

  auto roots = graph_->find_error_roots();

  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(roots[0]));
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "publisher_node");
  EXPECT_TRUE(info.not_reporting);
}

//}

/* TEST: a topic placeholder must not hijack the expected publisher's later real report //{ */

TEST_F(ErrorgraphTest, topic_placeholder_does_not_hijack_later_publisher_report)
{
  // The topic placeholder is created first (nobody has reported under "publisher_node.
  // publisher_comp" yet), *then* the real publisher reports for the first time. The lookup by
  // node id must not resolve to the topic placeholder just because it shares that identity.
  auto waiting_msg = create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp");
  graph_->add_element_from_msg(waiting_msg);

  // Force the topic placeholder into existence before the publisher ever reports.
  graph_->find_error_roots();

  // Now the publisher reports for the first time, with a real error.
  auto publisher_msg = create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "PUBLISHER_IS_BROKEN"}});
  graph_->add_element_from_msg(publisher_msg);

  auto publisher_elem = graph_->find_element(node_id_t{"publisher_node", "publisher_comp"});
  ASSERT_TRUE(publisher_elem.has_value());
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(publisher_elem.value()));
  const auto& info = std::get<Errorgraph::node_info_t>(publisher_elem.value());
  ASSERT_EQ(info.errors.size(), 1);
  EXPECT_EQ(info.errors[0].description, "PUBLISHER_IS_BROKEN");

  // The publisher's own error is the root of the topic wait.
  auto roots = graph_->find_error_roots();
  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(roots[0]));
  EXPECT_EQ(std::get<Errorgraph::node_info_t>(roots[0]).source_node.node, "publisher_node");
}

//}

/* TEST: find_error_roots reports every distinct dependent of the same missing topic //{ */

TEST_F(ErrorgraphTest, find_error_roots_waiting_for_topic_multiple_dependents_all_reported)
{
  // The expected publisher is alive and healthy, reporting for real.
  auto publisher_msg = create_element_msg("publisher_node", "publisher_comp", {});
  graph_->add_element_from_msg(publisher_msg);

  // Two different components both wait for the exact same topic from that same healthy publisher.
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiter_a", "comp_a", "/shared/topic", "publisher_node", "publisher_comp"));
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiter_b", "comp_b", "/shared/topic", "publisher_node", "publisher_comp"));

  auto roots = graph_->find_error_roots();

  // Publisher named as expected_publisher only -- every entry here should be a topic entry.
  ASSERT_EQ(roots.size(), 2);
  std::vector<Errorgraph::topic_info_t> topic_roots;
  for (const auto& root : roots)
    if (std::holds_alternative<Errorgraph::topic_info_t>(root))
      topic_roots.push_back(std::get<Errorgraph::topic_info_t>(root));

  // One entry per waiter -- neither dependent silently dropped.
  ASSERT_EQ(topic_roots.size(), 2);
  bool found_a = false, found_b = false;
  for (const auto& topic : topic_roots)
  {
    EXPECT_EQ(topic.topic_name, "/shared/topic");
    const auto out_msg = topic.to_msg();
    ASSERT_EQ(out_msg.errors.size(), 1);
    EXPECT_EQ(out_msg.errors[0].expected_publisher.node, "publisher_node");
    EXPECT_EQ(out_msg.errors[0].expected_publisher.component, "publisher_comp");
    if (topic.source_node.node == "waiter_a" && topic.source_node.component == "comp_a")
      found_a = true;
    if (topic.source_node.node == "waiter_b" && topic.source_node.component == "comp_b")
      found_b = true;
  }
  EXPECT_TRUE(found_a);
  EXPECT_TRUE(found_b);
}

//}

/* TEST: find_error_roots on a pure dependency loop with no genuine error //{ */

TEST_F(ErrorgraphTest, find_error_roots_pure_loop)
{
  // Circular dependency: node1 -> node2 -> node1, neither has a genuine error.
  // Every member of the loop must be reported, consistent with find_dependency_roots().
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);

  auto roots = graph_->find_error_roots();

  ASSERT_EQ(roots.size(), 2);
  bool found_node1 = false;
  bool found_node2 = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "node1")
      found_node1 = true;
    if (info.source_node.node == "node2")
      found_node2 = true;
  }
  EXPECT_TRUE(found_node1);
  EXPECT_TRUE(found_node2);
}

//}

/* TEST: find_dependency_roots //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_simple_chain)
{
  // Create chain: node3 -> node2 -> node1
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});
  auto msg3 = create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  node_id_t node3_id{"node3", "comp3"};
  auto roots = graph_->find_dependency_roots(node3_id);

  // Should trace back to node1
  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node1");
}

//}

/* TEST: find_dependency_roots with a chain ending at a healthy node //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_chain_ending_at_healthy_node_reports_last_waiter)
{
  // node3 -> node2 -> healthy node1: as in find_error_roots(), node2 is the root, not the healthy node1
  graph_->add_element_from_msg(create_element_msg("node1", "comp1", {}));
  graph_->add_element_from_msg(create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}}));
  graph_->add_element_from_msg(create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}}));

  auto roots = graph_->find_dependency_roots({"node3", "comp3"});

  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node2");
}

//}

/* TEST: find_dependency_roots of a healthy node //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_of_healthy_node_is_empty)
{
  // nothing blocks a healthy node
  graph_->add_element_from_msg(create_element_msg("node1", "comp1", {}));

  EXPECT_TRUE(graph_->find_dependency_roots({"node1", "comp1"}).empty());
}

//}

/* TEST: find_dependency_roots detects loops //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_detects_loop)
{
  // Create circular dependency: node1 -> node2 -> node1
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);

  node_id_t node1_id{"node1", "comp1"};
  bool loop_detected = false;
  auto roots = graph_->find_dependency_roots(node1_id, &loop_detected);

  // every member of the loop is returned, not just one representative
  EXPECT_TRUE(loop_detected);
  ASSERT_EQ(roots.size(), 2);
  bool found_node1 = false;
  bool found_node2 = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "node1")
      found_node1 = true;
    if (info.source_node.node == "node2")
      found_node2 = true;
  }
  EXPECT_TRUE(found_node1);
  EXPECT_TRUE(found_node2);
}

//}

/* TEST: find_dependency_roots detects a loop longer than 2 elements //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_detects_three_element_loop)
{
  // Create circular dependency: node1 -> node2 -> node3 -> node1, none has a genuine error.
  // Regression check that the cycle-membership marking (from the back-edge's ancestor to the
  // top of the DFS stack) generalizes past the trivial 2-element case.
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node3.comp3"}});
  auto msg3 = create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  node_id_t node1_id{"node1", "comp1"};
  bool loop_detected = false;
  auto roots = graph_->find_dependency_roots(node1_id, &loop_detected);

  EXPECT_TRUE(loop_detected);
  ASSERT_EQ(roots.size(), 3);
  bool found_node1 = false;
  bool found_node2 = false;
  bool found_node3 = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "node1")
      found_node1 = true;
    if (info.source_node.node == "node2")
      found_node2 = true;
    if (info.source_node.node == "node3")
      found_node3 = true;
  }
  EXPECT_TRUE(found_node1);
  EXPECT_TRUE(found_node2);
  EXPECT_TRUE(found_node3);
}

//}

/* TEST: find_dependency_roots does not mistake a diamond (reconverging, acyclic) graph for a loop //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_diamond_is_not_a_loop)
{
  // node4 waits for node2 and node3; node2 and node3 both wait for node1; node1 has a genuine
  // error. This is a DAG (diamond shape), not a cycle: node1 is reached twice via two different
  // paths, which must not be mistaken for a back-edge to an ancestor on the current path.
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ROOT_ERROR"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});
  auto msg3 = create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});
  errorgraph_element_msg_t msg4 = create_element_msg("node4", "comp4");
  errorgraph_error_msg_t w2;
  w2.type = errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
  w2.waited_for_node.node = "node2";
  w2.waited_for_node.component = "comp2";
  errorgraph_error_msg_t w3;
  w3.type = errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
  w3.waited_for_node.node = "node3";
  w3.waited_for_node.component = "comp3";
  msg4.errors.push_back(w2);
  msg4.errors.push_back(w3);

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);
  graph_->add_element_from_msg(msg4);

  node_id_t node4_id{"node4", "comp4"};
  bool loop_detected = false;
  auto roots = graph_->find_dependency_roots(node4_id, &loop_detected);

  EXPECT_FALSE(loop_detected);
  ASSERT_EQ(roots.size(), 1);
  const auto& info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(info.source_node.node, "node1");
}

//}

/* TEST: find_dependency_roots surfaces a genuine error mid-chain //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_surfaces_mid_chain_error)
{
  // Chain: node3 -> node2 -> node1, but node2 ALSO carries its own genuine error
  // in addition to waiting for node1.
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR"}});
  errorgraph_element_msg_t msg2 = create_element_msg("node2", "comp2");
  {
    errorgraph_error_msg_t wait_error;
    wait_error.stamp = clock_->now();
    wait_error.type = errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
    wait_error.waited_for_node.node = "node1";
    wait_error.waited_for_node.component = "comp1";
    msg2.errors.push_back(wait_error);

    errorgraph_error_msg_t regular_error;
    regular_error.stamp = clock_->now();
    regular_error.type = errorgraph_error_msg_t::TYPE_GENERAL;
    regular_error.description = "REGULAR_ERROR";
    msg2.errors.push_back(regular_error);
  }
  auto msg3 = create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  node_id_t node3_id{"node3", "comp3"};
  auto roots = graph_->find_dependency_roots(node3_id);

  // Both node1 (terminal, real error) and node2 (mid-chain, real error) must be reported --
  // node2's own error must not be silently skipped just because it's also waiting for node1.
  ASSERT_EQ(roots.size(), 2);
  bool found_node1 = false;
  bool found_node2 = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "node1" && info.source_node.component == "comp1")
      found_node1 = true;
    if (info.source_node.node == "node2" && info.source_node.component == "comp2")
      found_node2 = true;
  }
  EXPECT_TRUE(found_node1);
  EXPECT_TRUE(found_node2);
}

//}

/* TEST: find_dependency_roots attributes a topic-wait root to the waiting node //{ */

TEST_F(ErrorgraphTest, find_dependency_roots_attributes_topic_wait_to_waiting_node)
{
  // node1 waits for a topic expected from publisher_node -- traced root should be node1, not
  // publisher_node.
  auto msg = create_waiting_for_topic_msg("node1", "comp1", "/some/topic", "publisher_node", "publisher_comp");
  graph_->add_element_from_msg(msg);

  node_id_t node1_id{"node1", "comp1"};
  auto roots = graph_->find_dependency_roots(node1_id);

  ASSERT_EQ(roots.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::topic_info_t>(roots[0]));
  const auto& topic = std::get<Errorgraph::topic_info_t>(roots[0]);
  EXPECT_EQ(topic.topic_name, "/some/topic");
  EXPECT_EQ(topic.source_node.node, "node1");
  EXPECT_EQ(topic.source_node.component, "comp1");
  EXPECT_EQ(topic.expected_publisher.value_or(node_id_t{}).node, "publisher_node");
  EXPECT_EQ(topic.expected_publisher.value_or(node_id_t{}).component, "publisher_comp");
}

//}

/* TEST: find_roots returns all non-waiting nodes //{ */

TEST_F(ErrorgraphTest, find_roots_returns_all_non_waiting_nodes)
{
  // Create mix: some waiting, some not
  auto msg1 = create_element_msg("root1", "comp1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR"}});
  auto msg2 = create_element_msg("waiting", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "root1.comp1"}});
  auto msg3 = create_element_msg("root2", "comp3", {});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  auto roots = graph_->find_roots();

  // Should return both root1 and root2 (both not waiting)
  EXPECT_EQ(roots.size(), 2);
}

//}

/* TEST: find_roots with multiple errors on same node //{ */

TEST_F(ErrorgraphTest, find_roots_multiple_errors_same_node)
{
  // Node with both a waiting-for error and a regular error
  errorgraph_element_msg_t msg = create_element_msg("multi_error_node", "component");

  errorgraph_error_msg_t wait_error;
  wait_error.stamp = clock_->now();
  wait_error.type = errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE;
  wait_error.waited_for_node.node = "other_node";
  wait_error.waited_for_node.component = "other_comp";
  msg.errors.push_back(wait_error);

  errorgraph_error_msg_t regular_error;
  regular_error.stamp = clock_->now();
  regular_error.type = errorgraph_error_msg_t::TYPE_GENERAL;
  regular_error.description = "REGULAR_ERROR";
  msg.errors.push_back(regular_error);

  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_roots();

  // "other_node" is a root because it doesn't exist (not reporting).
  // "multi_error_node" is ALSO a root: it carries a genuine REGULAR_ERROR alongside its
  // waiting-for entry, so it must not be excluded just because it is also waiting for something.
  ASSERT_EQ(roots.size(), 2);
  bool found_other_node = false;
  bool found_multi_error_node = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "other_node" && info.source_node.component == "other_comp")
      found_other_node = true;
    if (info.source_node.node == "multi_error_node" && info.source_node.component == "component")
      found_multi_error_node = true;
  }
  EXPECT_TRUE(found_other_node);
  EXPECT_TRUE(found_multi_error_node);
}

//}

/* TEST: find_roots on a pure dependency loop with no genuine error //{ */

TEST_F(ErrorgraphTest, find_roots_pure_loop)
{
  // Circular dependency: node1 -> node2 -> node1, neither has a genuine error.
  // Every member of the loop must be reported, consistent with find_dependency_roots().
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node1.comp1"}});

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);

  auto roots = graph_->find_roots();

  ASSERT_EQ(roots.size(), 2);
  bool found_node1 = false;
  bool found_node2 = false;
  for (const auto& root : roots)
  {
    const auto& info = std::get<Errorgraph::node_info_t>(root);
    if (info.source_node.node == "node1")
      found_node1 = true;
    if (info.source_node.node == "node2")
      found_node2 = true;
  }
  EXPECT_TRUE(found_node1);
  EXPECT_TRUE(found_node2);
}

//}

/* TEST: find_roots attributes a topic-wait root to the waiting node //{ */

TEST_F(ErrorgraphTest, find_roots_attributes_topic_wait_to_waiting_node)
{
  auto publisher_msg = create_element_msg("publisher_node", "publisher_comp", {});
  graph_->add_element_from_msg(publisher_msg);

  auto msg = create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp");
  graph_->add_element_from_msg(msg);

  auto roots = graph_->find_roots();

  // Filter to the topic entry (the healthy publisher is also a root here, separately).
  std::vector<Errorgraph::topic_info_t> topic_roots;
  for (const auto& root : roots)
    if (std::holds_alternative<Errorgraph::topic_info_t>(root))
      topic_roots.push_back(std::get<Errorgraph::topic_info_t>(root));

  ASSERT_EQ(topic_roots.size(), 1);
  EXPECT_EQ(topic_roots[0].source_node.node, "waiting_node");
  EXPECT_EQ(topic_roots[0].source_node.component, "component");
  EXPECT_EQ(topic_roots[0].expected_publisher.value_or(node_id_t{}).node, "publisher_node");
  EXPECT_EQ(topic_roots[0].expected_publisher.value_or(node_id_t{}).component, "publisher_comp");
}

//}

/* TEST: find_leaves identifies leaf nodes //{ */

TEST_F(ErrorgraphTest, find_leaves_identifies_leaf_nodes)
{
  // node1 <- node2 <- node3 (arrows show "waiting for" direction)
  // node1 is a leaf (nobody waits for it)
  auto msg1 = create_element_msg("node3", "comp3", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR"}});
  auto msg2 = create_element_msg("node2", "comp2", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node3.comp3"}});
  auto msg3 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "node2.comp2"}});
  // node1 is waiting for node2, which is waiting for node3

  graph_->add_element_from_msg(msg1);
  graph_->add_element_from_msg(msg2);
  graph_->add_element_from_msg(msg3);

  auto leaves = graph_->find_leaves();

  // node1 is a leaf (nobody depends on it)
  ASSERT_EQ(leaves.size(), 1);
  const auto& leaf_info = std::get<Errorgraph::node_info_t>(leaves[0]);
  EXPECT_EQ(leaf_info.source_node.node, "node1");

  // Find roots should return node3
  // node3 is a root (nobody it waits for has error)
  auto roots = graph_->find_roots();
  ASSERT_EQ(roots.size(), 1);
  const auto& root_info = std::get<Errorgraph::node_info_t>(roots[0]);
  EXPECT_EQ(root_info.source_node.node, "node3");
}

//}

/* TEST: topic element creation when waiting for topic //{ */

TEST_F(ErrorgraphTest, waiting_for_topic_creates_topic_element)
{
  auto msg = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC, "/test/topic"}});
  graph_->add_element_from_msg(msg);

  // Trigger graph building (prepare_graph creates missing elements)
  graph_->find_error_roots();

  // Check that topic element was created
  auto topic_elem = graph_->find_element("/test/topic");
  ASSERT_TRUE(topic_elem.has_value());
  ASSERT_TRUE(std::holds_alternative<Errorgraph::topic_info_t>(topic_elem.value()));
  const auto& topic = std::get<Errorgraph::topic_info_t>(topic_elem.value());
  EXPECT_EQ(topic.topic_name, "/test/topic");
  // not attributed to anyone outside of the roots, and no expected publisher was given
  EXPECT_EQ(topic.source_node, node_id_t{});
  EXPECT_FALSE(topic.expected_publisher.has_value());
}

//}

/* TEST: node becomes not reporting after delay //{ */
TEST_F(ErrorgraphTest, node_becomes_not_reporting_after_delay)
{
  auto msg = create_element_msg("old_node", "comp", {});
  // Set timestamp far in the past
  msg.stamp = rclcpp::Time(static_cast<uint64_t>(0), RCL_ROS_TIME);
  graph_->add_element_from_msg(msg);
  // Trigger graph building
  auto elem = graph_->find_element(node_id_t{"old_node", "comp"});
  ASSERT_TRUE(elem.has_value());
  const auto& info = std::get<Errorgraph::node_info_t>(elem.value());
  EXPECT_TRUE(info.not_reporting);

  // Now add a recent message
  auto recent_msg = create_element_msg("old_node", "comp", {});
  graph_->add_element_from_msg(recent_msg);
  auto elem2 = graph_->find_element(node_id_t{"old_node", "comp"});
  ASSERT_TRUE(elem2.has_value());
  const auto& info2 = std::get<Errorgraph::node_info_t>(elem2.value());
  EXPECT_FALSE(info2.not_reporting);
}

//}

/* TEST: graph rebuilds after updates //{ */

TEST_F(ErrorgraphTest, graph_rebuilds_after_updates)
{
  auto msg1 = create_element_msg("node1", "comp1", {{errorgraph_error_msg_t::TYPE_GENERAL, "ERROR"}});
  graph_->add_element_from_msg(msg1);

  auto roots1 = graph_->find_error_roots();
  EXPECT_EQ(roots1.size(), 1);

  // Update node to no error
  auto msg2 = create_element_msg("node1", "comp1", {});
  graph_->add_element_from_msg(msg2);

  auto roots2 = graph_->find_error_roots();
  EXPECT_TRUE(roots2.empty());
}

//}

/* TEST: find_element returns nullopt for nonexistent elements //{ */

TEST_F(ErrorgraphTest, find_element_returns_nullopt_for_nonexistent)
{
  auto elem = graph_->find_element(node_id_t{"nonexistent", "node"});
  EXPECT_FALSE(elem.has_value());

  auto topic = graph_->find_element("/nonexistent/topic");
  EXPECT_FALSE(topic.has_value());
}

//}
/* TEST: write_dot does not print a bogus age for topic elements //{ */

TEST_F(ErrorgraphTest, write_dot_omits_age_for_topic_elements)
{
  // A node waiting for a topic creates a topic element as an intermediate vertex. Topic elements
  // never go through add_element_from_msg(), so their stamp is never updated -- write_dot() must
  // not print a meaningless "age:" line for them.
  auto msg = create_element_msg("waiting_node", "component", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC, "/some/topic"}});
  graph_->add_element_from_msg(msg);

  std::ostringstream oss;
  graph_->write_dot(oss);
  const std::string dot = oss.str();

  ASSERT_NE(dot.find("waiting_node"), std::string::npos);
  ASSERT_NE(dot.find("/some/topic"), std::string::npos);
  // Exactly one "age:" should appear -- for the reporting node, not for the topic vertex.
  const size_t age_count = [&dot]() {
    size_t count = 0;
    size_t pos = 0;
    while ((pos = dot.find("age:", pos)) != std::string::npos)
    {
      ++count;
      pos += 4;
    }
    return count;
  }();
  EXPECT_EQ(age_count, 1);
}

//}

/* TEST: get_graph() snapshot //{ */

namespace
{
  // compares two lists of roots through their messages and not_reporting, index by index
  void expect_same_roots(const std::vector<Errorgraph::element_info_t>& a, const std::vector<Errorgraph::element_info_t>& b)
  {
    ASSERT_EQ(a.size(), b.size());
    for (size_t i = 0; i < a.size(); i++)
    {
      ASSERT_EQ(a[i].index(), b[i].index());
      const auto msg = [](const auto& info) { return std::visit([](const auto& x) { return x.to_msg(); }, info); };
      const auto not_reporting = [](const auto& info) { return std::visit([](const auto& x) { return x.not_reporting; }, info); };
      EXPECT_EQ(msg(a[i]), msg(b[i])) << "root " << i;
      EXPECT_EQ(not_reporting(a[i]), not_reporting(b[i])) << "root " << i;
    }
  }

  const Errorgraph::graph_element_t* find_node(const Errorgraph::graph_t& graph, const std::string& node)
  {
    for (const auto& element : graph.elements)
      if (const auto* info = std::get_if<Errorgraph::node_info_t>(&element.info); info != nullptr && info->source_node.node == node)
        return &element;
    return nullptr;
  }

  const Errorgraph::graph_element_t* find_topic(const Errorgraph::graph_t& graph, const std::string& topic)
  {
    for (const auto& element : graph.elements)
      if (const auto* info = std::get_if<Errorgraph::topic_info_t>(&element.info); info != nullptr && info->topic_name == topic)
        return &element;
    return nullptr;
  }
} // namespace

TEST_F(ErrorgraphTest, get_graph_elements_and_edges)
{
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/t", "publisher", "main"));
  graph_->add_element_from_msg(create_element_msg("publisher", "main"));

  const auto graph = graph_->get_graph();

  ASSERT_EQ(graph.elements.size(), 3);
  const auto* waiting = find_node(graph, "waiting_node");
  const auto* publisher = find_node(graph, "publisher");
  const auto* topic = find_topic(graph, "/t");
  ASSERT_NE(waiting, nullptr);
  ASSERT_NE(publisher, nullptr);
  ASSERT_NE(topic, nullptr);
  EXPECT_EQ(waiting->waiting_for, std::vector<size_t>{topic->id});
  EXPECT_TRUE(topic->waiting_for.empty());
  EXPECT_TRUE(topic->error_root);
  EXPECT_FALSE(waiting->error_root);
  EXPECT_FALSE(publisher->error_root);
  for (const auto& element : graph.elements)
    for (const auto id : element.waiting_for)
      EXPECT_TRUE(std::any_of(graph.elements.begin(), graph.elements.end(), [id](const auto& other) { return other.id == id; }));
}

TEST_F(ErrorgraphTest, get_graph_repeated_wait_is_one_edge)
{
  // a message may list the same wait twice (ErrorPublisher never sends that, but the graph does not rely on it)
  using error_msg_t = errorgraph_error_msg_t;
  graph_->add_element_from_msg(create_element_msg("waiting_node", "component",
                                                  {{error_msg_t::TYPE_WAITING_FOR_NODE, "other.main"},
                                                   {error_msg_t::TYPE_WAITING_FOR_NODE, "other.main"},
                                                   {error_msg_t::TYPE_WAITING_FOR_TOPIC, "/t"},
                                                   {error_msg_t::TYPE_WAITING_FOR_TOPIC, "/t"}}));
  graph_->add_element_from_msg(create_element_msg("other", "main", {{error_msg_t::TYPE_GENERAL, "broken"}}));

  const auto graph = graph_->get_graph();

  const auto* waiting = find_node(graph, "waiting_node");
  const auto* other = find_node(graph, "other");
  const auto* topic = find_topic(graph, "/t");
  ASSERT_NE(waiting, nullptr);
  ASSERT_NE(other, nullptr);
  ASSERT_NE(topic, nullptr);
  EXPECT_EQ(waiting->waiting_for, (std::vector<size_t>{other->id, topic->id}));
}

TEST_F(ErrorgraphTest, get_graph_error_roots_match_find_error_roots)
{
  const auto check = [this]() {
    const auto graph = graph_->get_graph();
    const auto roots = graph_->find_error_roots();
    expect_same_roots(graph.error_roots, roots);
    // the elements flagged as roots are exactly the ones the roots come from
    std::vector<Errorgraph::element_info_t> flagged;
    for (const auto& element : graph.elements)
    {
      if (!element.error_root)
        continue;
      if (std::holds_alternative<Errorgraph::node_info_t>(element.info))
      {
        flagged.push_back(element.info);
      } else
      {
        // a topic root is reported once per node waiting for it
        for (const auto& root : roots)
          if (const auto* topic = std::get_if<Errorgraph::topic_info_t>(&root);
              topic != nullptr && topic->topic_name == std::get<Errorgraph::topic_info_t>(element.info).topic_name)
            flagged.push_back(root);
      }
    }
    EXPECT_EQ(flagged.size(), roots.size());
  };

  // (a) topic expected from a healthy publisher
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/t", "publisher", "main"));
  graph_->add_element_from_msg(create_element_msg("publisher", "main"));
  check();

  // (b) topic expected from an unhealthy publisher
  graph_ = std::make_unique<Errorgraph>(clock_);
  graph_->add_element_from_msg(create_element_msg("publisher", "main", {{errorgraph_error_msg_t::TYPE_GENERAL, "BROKEN"}}));
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/t", "publisher", "main"));
  check();

  // (c) waiting_node -> /some/topic (expected from publisher_node) -> publisher_node -> broken_node
  graph_ = std::make_unique<Errorgraph>(clock_);
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/some/topic", "publisher_node", "publisher_comp"));
  graph_->add_element_from_msg(
      create_element_msg("publisher_node", "publisher_comp", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "broken_node.broken_comp"}}));
  graph_->add_element_from_msg(create_element_msg("broken_node", "broken_comp", {{errorgraph_error_msg_t::TYPE_GENERAL, "BROKEN"}}));
  check();

  // (d) a loop: a waits for b, b waits for a
  graph_ = std::make_unique<Errorgraph>(clock_);
  graph_->add_element_from_msg(create_element_msg("a", "main", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "b.main"}}));
  graph_->add_element_from_msg(create_element_msg("b", "main", {{errorgraph_error_msg_t::TYPE_WAITING_FOR_NODE, "a.main"}}));
  check();
  EXPECT_FALSE(graph_->get_graph().error_roots.empty());
}

TEST_F(ErrorgraphTest, get_graph_not_reporting)
{
  auto msg = create_element_msg("stale", "main");
  msg.stamp = clock_->now() - rclcpp::Duration::from_seconds(10.0);
  graph_->add_element_from_msg(msg);

  const auto graph = graph_->get_graph();

  ASSERT_EQ(graph.elements.size(), 1);
  ASSERT_TRUE(std::holds_alternative<Errorgraph::node_info_t>(graph.elements[0].info));
  EXPECT_TRUE(std::get<Errorgraph::node_info_t>(graph.elements[0].info).not_reporting);
  const auto graph_msg = graph.to_msg();
  ASSERT_EQ(graph_msg.elements.size(), 1);
  EXPECT_TRUE(graph_msg.elements[0].not_reporting);
}

TEST_F(ErrorgraphTest, graph_to_msg)
{
  graph_->add_element_from_msg(create_waiting_for_topic_msg("waiting_node", "component", "/t", "publisher", "main"));
  graph_->add_element_from_msg(create_element_msg("publisher", "main"));

  const auto graph = graph_->get_graph();
  const auto msg = graph.to_msg();

  EXPECT_EQ(rclcpp::Time(msg.stamp, graph.stamp.get_clock_type()), graph.stamp);
  ASSERT_EQ(msg.elements.size(), graph.elements.size());
  for (size_t i = 0; i < msg.elements.size(); i++)
  {
    EXPECT_EQ(msg.elements[i].id, graph.elements[i].id);
    EXPECT_EQ(std::vector<size_t>(msg.elements[i].waiting_for.begin(), msg.elements[i].waiting_for.end()), graph.elements[i].waiting_for);
    EXPECT_EQ(msg.elements[i].error_root, graph.elements[i].error_root);
  }

  const auto waiting = std::find_if(msg.elements.begin(), msg.elements.end(), [](const auto& e) { return e.source_node.node == "waiting_node"; });
  ASSERT_NE(waiting, msg.elements.end());
  EXPECT_EQ(waiting->type, mrs_msgs::msg::ErrorgraphGraphElement::TYPE_NODE);
  EXPECT_EQ(waiting->source_node.component, "component");
  ASSERT_EQ(waiting->errors.size(), 1);
  EXPECT_EQ(waiting->errors[0].type, errorgraph_error_msg_t::TYPE_WAITING_FOR_TOPIC);

  const auto topic = std::find_if(msg.elements.begin(), msg.elements.end(), [](const auto& e) { return e.topic_name == "/t"; });
  ASSERT_NE(topic, msg.elements.end());
  EXPECT_EQ(topic->type, mrs_msgs::msg::ErrorgraphGraphElement::TYPE_TOPIC);
  EXPECT_EQ(topic->expected_publisher.node, "publisher");
  EXPECT_EQ(topic->expected_publisher.component, "main");
  EXPECT_TRUE(topic->error_root);
}

//}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
