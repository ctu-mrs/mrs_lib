#include <gtest/gtest.h>
#include <rclcpp/executor.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/errorgraph/error_publisher.h>
#include <mrs_msgs/msg/errorgraph_element.hpp>
#include <mrs_msgs/msg/errorgraph_element_array.hpp>
#include <mrs_msgs/msg/errorgraph_error.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using namespace mrs_lib::errorgraph;
using namespace std::chrono_literals;

class ErrorPublisherTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("error_publisher_test_node");
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    clock_ = node_->get_clock();

    // Subscribe to the errors topic published by ErrorPublisher
    // received_arrays_: the arrays, received_msgs_: all their elements in order
    sub_ =
        node_->create_subscription<mrs_msgs::msg::ErrorgraphElementArray>("~/errors", 100, [this](const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) {
          std::scoped_lock lck(mtx_);
          received_arrays_.push_back(*msg);
          for (const auto& element : msg->elements)
            received_msgs_.push_back(element);
        });
  }

  void TearDown() override
  {
    publisher_.reset();
    sub_.reset();
    executor_->remove_node(node_);
    executor_.reset();
    node_.reset();
  }

  /// \brief Create the ErrorPublisher with a fast publish rate for testing.
  void createPublisher(const rclcpp::Rate& rate = rclcpp::Rate(50.0))
  {
    publisher_ = std::make_unique<ErrorPublisher>(node_, clock_, "test_node", "test_component", rate);
  }

  /// \brief Spin the node until at least `count` messages are received or timeout.
  bool waitForMessages(size_t count, double timeout_s = 3.0)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::duration<double>(timeout_s))
    {
      executor_->spin_some();
      {
        std::scoped_lock lck(mtx_);
        if (received_msgs_.size() >= count)
          return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  /// \brief Spin the node until an array whose elements are stamped after `time` is received or timeout.
  bool waitForArrayStampedAfter(const rclcpp::Time& time, double timeout_s = 3.0)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::duration<double>(timeout_s))
    {
      executor_->spin_some();
      if (!getArraysStampedAfter(time).empty())
        return true;
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  /// \brief Spin the node until at least `count` arrays are received or timeout.
  bool waitForArrays(size_t count, double timeout_s = 3.0)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::duration<double>(timeout_s))
    {
      executor_->spin_some();
      {
        std::scoped_lock lck(mtx_);
        if (received_arrays_.size() >= count)
          return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  /// \brief Get a copy of received arrays.
  std::vector<mrs_msgs::msg::ErrorgraphElementArray> getReceivedArrays()
  {
    std::scoped_lock lck(mtx_);
    return received_arrays_;
  }

  /// \brief Get a copy of the received arrays whose elements are stamped after `time`.
  std::vector<mrs_msgs::msg::ErrorgraphElementArray> getArraysStampedAfter(const rclcpp::Time& time)
  {
    std::vector<mrs_msgs::msg::ErrorgraphElementArray> ret;
    for (const auto& array : getReceivedArrays())
      if (!array.elements.empty() && rclcpp::Time(array.elements[0].stamp, clock_->get_clock_type()) > time)
        ret.push_back(array);
    return ret;
  }

  /// \brief Get a copy of received messages.
  std::vector<mrs_msgs::msg::ErrorgraphElement> getReceivedMessages()
  {
    std::scoped_lock lck(mtx_);
    return received_msgs_;
  }

  /// \brief Clear received messages.
  void clearReceivedMessages()
  {
    std::scoped_lock lck(mtx_);
    received_msgs_.clear();
    received_arrays_.clear();
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::Executor> executor_;
  rclcpp::Clock::SharedPtr clock_;
  std::unique_ptr<ErrorPublisher> publisher_;
  rclcpp::Subscription<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr sub_;
  std::mutex mtx_;
  std::vector<mrs_msgs::msg::ErrorgraphElement> received_msgs_;
  std::vector<mrs_msgs::msg::ErrorgraphElementArray> received_arrays_;
};

/* TEST: publishes one array with one element per tick //{ */

TEST_F(ErrorPublisherTest, publishes_one_array_with_one_element_per_tick)
{
  createPublisher();

  ASSERT_TRUE(waitForArrays(2));

  for (const auto& array : getReceivedArrays())
  {
    ASSERT_EQ(array.elements.size(), 1u);
    EXPECT_EQ(array.elements[0].source_node.node, "test_node");
    EXPECT_EQ(array.elements[0].source_node.component, "test_component");
  }
}

//}

/* TEST: publishes messages with correct source node //{ */

TEST_F(ErrorPublisherTest, publishes_with_correct_source_node)
{
  createPublisher();
  publisher_->addOneshotError("some error");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  ASSERT_GE(msgs.size(), 1);

  // Find a message that contains our error (first message may be empty if timer fires before addOneshotError)
  bool found = false;
  for (const auto& msg : msgs)
  {
    EXPECT_EQ(msg.source_node.node, "test_node");
    EXPECT_EQ(msg.source_node.component, "test_component");
    if (!msg.errors.empty())
      found = true;
  }
  EXPECT_TRUE(found);
}

//}

/* TEST: publishes no-error message when no errors added //{ */

TEST_F(ErrorPublisherTest, publishes_empty_errors_when_none_added)
{
  createPublisher();

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  ASSERT_GE(msgs.size(), 1);
  // At least the first message should have an empty errors list (no errors were added)
  EXPECT_TRUE(msgs[0].errors.empty());
}

//}

/* TEST: addGeneralError appears in published message //{ */

TEST_F(ErrorPublisherTest, add_general_error_appears_in_message)
{
  createPublisher();
  publisher_->addGeneralError(0, "sensor_failure");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  bool found = false;
  for (const auto& msg : msgs)
  {
    for (const auto& error : msg.errors)
    {
      if (error.description == "sensor_failure")
      {
        found = true;
        break;
      }
    }
  }
  EXPECT_TRUE(found);
}

//}

/* TEST: addGeneralError deduplicates by id //{ */

TEST_F(ErrorPublisherTest, add_general_error_deduplicates_by_id)
{
  createPublisher(rclcpp::Rate(2.0)); // Slow publish rate so errors accumulate
  publisher_->addGeneralError(1, "first_description");
  publisher_->addGeneralError(1, "updated_description");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  // Find a message with errors
  for (const auto& msg : msgs)
  {
    if (msg.errors.empty())
      continue;

    // Should have exactly one error with id 1, not two
    int count = 0;
    for (const auto& error : msg.errors)
    {
      if (error.description == "first_description" || error.description == "updated_description")
        count++;
    }
    // The id-based dedup should keep only one entry
    EXPECT_EQ(count, 1);
    // And it should be the updated one
    bool has_updated = false;
    for (const auto& error : msg.errors)
    {
      if (error.description == "updated_description")
        has_updated = true;
    }
    EXPECT_TRUE(has_updated);
    break;
  }
}

//}

/* TEST: addGeneralError keeps different ids separate //{ */

TEST_F(ErrorPublisherTest, add_general_error_different_ids_kept_separate)
{
  createPublisher(rclcpp::Rate(2.0));
  publisher_->addGeneralError(1, "error_one");
  publisher_->addGeneralError(2, "error_two");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  for (const auto& msg : msgs)
  {
    if (msg.errors.size() >= 2)
    {
      bool found_one = false, found_two = false;
      for (const auto& error : msg.errors)
      {
        if (error.description == "error_one")
          found_one = true;
        if (error.description == "error_two")
          found_two = true;
      }
      EXPECT_TRUE(found_one);
      EXPECT_TRUE(found_two);
      break;
    }
  }
}

//}

/* TEST: addOneshotError does not deduplicate //{ */

TEST_F(ErrorPublisherTest, add_oneshot_error_no_dedup)
{
  createPublisher(rclcpp::Rate(2.0));
  publisher_->addOneshotError("duplicate_error");
  publisher_->addOneshotError("duplicate_error");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  for (const auto& msg : msgs)
  {
    int count = 0;
    for (const auto& error : msg.errors)
    {
      if (error.description == "duplicate_error")
        count++;
    }
    if (count > 0)
    {
      // Both oneshot errors should be present
      EXPECT_EQ(count, 2);
      break;
    }
  }
}

//}

/* TEST: addWaitingForNodeError appears with correct type and node_id //{ */

TEST_F(ErrorPublisherTest, add_waiting_for_node_error)
{
  createPublisher(rclcpp::Rate(2.0));
  node_id_t waited_node{"other_node", "other_component"};
  publisher_->addWaitingForNodeError(waited_node);

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  bool found = false;
  for (const auto& msg : msgs)
  {
    for (const auto& error : msg.errors)
    {
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE)
      {
        EXPECT_EQ(error.waited_for_node.node, "other_node");
        EXPECT_EQ(error.waited_for_node.component, "other_component");
        found = true;
      }
    }
  }
  EXPECT_TRUE(found);
}

//}

/* TEST: addWaitingForNodeError deduplicates by node_id //{ */

TEST_F(ErrorPublisherTest, add_waiting_for_node_error_deduplicates)
{
  createPublisher(rclcpp::Rate(2.0));
  node_id_t waited_node{"dep_node", "dep_comp"};
  publisher_->addWaitingForNodeError(waited_node);
  publisher_->addWaitingForNodeError(waited_node);

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  for (const auto& msg : msgs)
  {
    int count = 0;
    for (const auto& error : msg.errors)
    {
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE && error.waited_for_node.node == "dep_node")
        count++;
    }
    if (count > 0)
    {
      EXPECT_EQ(count, 1);
      break;
    }
  }
}

//}

/* TEST: addWaitingForTopicError appears with correct type and topic //{ */

TEST_F(ErrorPublisherTest, add_waiting_for_topic_error)
{
  createPublisher(rclcpp::Rate(2.0));
  publisher_->addWaitingForTopicError("/some/topic");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  bool found = false;
  for (const auto& msg : msgs)
  {
    for (const auto& error : msg.errors)
    {
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC)
      {
        EXPECT_EQ(error.waited_for_topic, "/some/topic");
        found = true;
      }
    }
  }
  EXPECT_TRUE(found);
}

//}

/* TEST: addWaitingForTopicError deduplicates by topic name //{ */

TEST_F(ErrorPublisherTest, add_waiting_for_topic_error_deduplicates)
{
  createPublisher(rclcpp::Rate(2.0));
  publisher_->addWaitingForTopicError("/dup/topic");
  publisher_->addWaitingForTopicError("/dup/topic");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  for (const auto& msg : msgs)
  {
    int count = 0;
    for (const auto& error : msg.errors)
    {
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC && error.waited_for_topic == "/dup/topic")
        count++;
    }
    if (count > 0)
    {
      EXPECT_EQ(count, 1);
      break;
    }
  }
}

//}

/* TEST: errors are cleared after publish //{ */

TEST_F(ErrorPublisherTest, errors_cleared_after_publish)
{
  createPublisher(rclcpp::Rate(50.0)); // Fast rate
  publisher_->addOneshotError("transient_error");

  // Wait for first message with the error
  ASSERT_TRUE(waitForMessages(1));

  // Clear and wait for more messages — subsequent ones should be empty
  clearReceivedMessages();
  ASSERT_TRUE(waitForMessages(2));

  auto msgs = getReceivedMessages();
  // At least one of the subsequent messages should have no errors
  bool found_empty = false;
  for (const auto& msg : msgs)
  {
    if (msg.errors.empty())
    {
      found_empty = true;
      break;
    }
  }
  EXPECT_TRUE(found_empty);
}

//}

/* TEST: addGeneralError with enum type //{ */

TEST_F(ErrorPublisherTest, add_general_error_with_enum)
{
  enum class TestError : uint8_t
  {
    SENSOR_FAIL = 0,
    COMM_FAIL = 1,
  };

  createPublisher(rclcpp::Rate(2.0));
  publisher_->addGeneralError(TestError::SENSOR_FAIL, "sensor_failed");
  publisher_->addGeneralError(TestError::COMM_FAIL, "comm_failed");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  bool found_sensor = false, found_comm = false;
  for (const auto& msg : msgs)
  {
    for (const auto& error : msg.errors)
    {
      if (error.description == "sensor_failed")
        found_sensor = true;
      if (error.description == "comm_failed")
        found_comm = true;
    }
  }
  EXPECT_TRUE(found_sensor);
  EXPECT_TRUE(found_comm);
}

//}

/* TEST: addGeneralError with enum deduplicates same as integer id //{ */

TEST_F(ErrorPublisherTest, add_general_error_enum_deduplicates)
{
  enum class TestError : uint8_t
  {
    MY_ERROR = 5,
  };

  createPublisher(rclcpp::Rate(2.0));
  publisher_->addGeneralError(TestError::MY_ERROR, "old_desc");
  publisher_->addGeneralError(TestError::MY_ERROR, "new_desc");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  for (const auto& msg : msgs)
  {
    if (msg.errors.empty())
      continue;
    bool has_old = false, has_new = false;
    for (const auto& error : msg.errors)
    {
      if (error.description == "old_desc")
        has_old = true;
      if (error.description == "new_desc")
        has_new = true;
    }
    if (has_new || has_old)
    {
      EXPECT_FALSE(has_old);
      EXPECT_TRUE(has_new);
      break;
    }
  }
}

//}

/* TEST: mixed error types in single publish //{ */

TEST_F(ErrorPublisherTest, mixed_error_types_single_publish)
{
  createPublisher(rclcpp::Rate(2.0));
  publisher_->addGeneralError(0, "general_err");
  publisher_->addOneshotError("oneshot_err");
  publisher_->addWaitingForNodeError(node_id_t{"waited_node", "waited_comp"});
  publisher_->addWaitingForTopicError("/waited/topic");

  ASSERT_TRUE(waitForMessages(1));

  auto msgs = getReceivedMessages();
  bool found_general = false, found_oneshot = false, found_node = false, found_topic = false;
  for (const auto& msg : msgs)
  {
    for (const auto& error : msg.errors)
    {
      if (error.description == "general_err")
        found_general = true;
      if (error.description == "oneshot_err")
        found_oneshot = true;
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE)
        found_node = true;
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC)
        found_topic = true;
    }
  }
  EXPECT_TRUE(found_general);
  EXPECT_TRUE(found_oneshot);
  EXPECT_TRUE(found_node);
  EXPECT_TRUE(found_topic);
}

//}

/* TEST: handles share one array //{ */

TEST_F(ErrorPublisherTest, handles_share_one_array)
{
  createPublisher();
  auto lat = publisher_->createComponent("lat");
  auto alt = publisher_->createComponent("alt");
  lat->addOneshotError("lat err");

  std::optional<mrs_msgs::msg::ErrorgraphElementArray> with_error;
  const auto start = std::chrono::steady_clock::now();
  while (!with_error && std::chrono::steady_clock::now() - start < 3s)
  {
    waitForArrays(1, 0.1);
    for (const auto& array : getReceivedArrays())
      for (const auto& element : array.elements)
        for (const auto& error : element.errors)
          if (error.description == "lat err")
            with_error = array;
  }
  ASSERT_TRUE(with_error);

  const auto& elements = with_error->elements;
  ASSERT_EQ(elements.size(), 3u);
  EXPECT_EQ(elements[0].source_node.component, "test_component");
  EXPECT_EQ(elements[1].source_node.component, "lat");
  EXPECT_EQ(elements[2].source_node.component, "alt");
  for (const auto& element : elements)
    EXPECT_EQ(element.source_node.node, "test_node");
  EXPECT_TRUE(elements[0].errors.empty());
  ASSERT_EQ(elements[1].errors.size(), 1u);
  EXPECT_EQ(elements[1].errors[0].description, "lat err");
  EXPECT_TRUE(elements[2].errors.empty());
}

//}

/* TEST: handles create no publisher //{ */

TEST_F(ErrorPublisherTest, handles_create_no_publisher)
{
  createPublisher();
  auto lat = publisher_->createComponent("lat");
  auto alt = publisher_->createComponent("alt");

  ASSERT_TRUE(waitForArrays(1));
  const std::string topic = node_->get_node_topics_interface()->resolve_topic_name("~/errors");
  EXPECT_EQ(node_->count_publishers(topic), 1u);
}

//}

/* TEST: a destroyed handle's element disappears //{ */

TEST_F(ErrorPublisherTest, component_destroyed_removes_its_element)
{
  createPublisher();
  auto lat = publisher_->createComponent("lat");

  ASSERT_TRUE(waitForArrayStampedAfter(clock_->now()));
  EXPECT_EQ(getReceivedArrays().back().elements.size(), 2u);

  lat.reset();
  const auto reset_time = clock_->now();

  ASSERT_TRUE(waitForArrayStampedAfter(reset_time));
  for (const auto& array : getArraysStampedAfter(reset_time))
  {
    ASSERT_EQ(array.elements.size(), 1u);
    EXPECT_EQ(array.elements[0].source_node.component, "test_component");
  }
}

//}

/* TEST: a handle outlives its parent //{ */

TEST_F(ErrorPublisherTest, handle_outlives_parent)
{
  createPublisher();
  auto lat = publisher_->createComponent("lat");
  publisher_.reset();
  const auto reset_time = clock_->now();
  lat->addOneshotError("still here");

  ASSERT_TRUE(waitForArrayStampedAfter(clock_->now()));
  bool found = false;
  for (const auto& array : getArraysStampedAfter(reset_time))
  {
    ASSERT_EQ(array.elements.size(), 1u);
    EXPECT_EQ(array.elements[0].source_node.component, "lat");
    for (const auto& error : array.elements[0].errors)
      if (error.description == "still here")
        found = true;
  }
  EXPECT_TRUE(found);
}

//}

/* TEST: dedup is per component //{ */

TEST_F(ErrorPublisherTest, dedup_is_per_component)
{
  createPublisher(rclcpp::Rate(2.0));
  auto lat = publisher_->createComponent("lat");

  publisher_->addGeneralError(1, "a");
  lat->addGeneralError(1, "b");
  publisher_->addWaitingForTopicError("/t");
  lat->addWaitingForTopicError("/t");

  ASSERT_TRUE(waitForArrays(1));
  const auto array = getReceivedArrays().front();
  ASSERT_EQ(array.elements.size(), 2u);
  for (const auto& element : array.elements)
  {
    ASSERT_EQ(element.errors.size(), 2u) << element.source_node.component;
    EXPECT_EQ(element.errors[0].type, mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL);
    EXPECT_EQ(element.errors[0].description, element.source_node.component == "lat" ? "b" : "a");
    EXPECT_EQ(element.errors[1].type, mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC);
    EXPECT_EQ(element.errors[1].waited_for_topic, "/t");
  }
}

//}

/* TEST: handles with the same name merge into one element //{ */

TEST_F(ErrorPublisherTest, same_name_components_merge_into_one_element)
{
  createPublisher(rclcpp::Rate(2.0));
  auto lat1 = publisher_->createComponent("lat");
  auto lat2 = publisher_->createComponent("lat");
  lat1->addOneshotError("one");
  lat2->addOneshotError("two");

  ASSERT_TRUE(waitForArrays(1));
  const auto array = getReceivedArrays().front();
  ASSERT_EQ(array.elements.size(), 2u);
  EXPECT_EQ(array.elements[0].source_node.component, "test_component");
  EXPECT_EQ(array.elements[1].source_node.component, "lat");
  ASSERT_EQ(array.elements[1].errors.size(), 2u);
  EXPECT_EQ(array.elements[1].errors[0].description, "one");
  EXPECT_EQ(array.elements[1].errors[1].description, "two");
}

//}

/* TEST: concurrent adds from handles are all published //{ */

TEST_F(ErrorPublisherTest, concurrent_adds_from_handles_are_all_published)
{
  createPublisher(rclcpp::Rate(50.0));
  std::vector<std::unique_ptr<ErrorPublisher>> handles;
  for (int i = 0; i < 2; i++)
    handles.push_back(publisher_->createComponent("h" + std::to_string(i)));

  // two threads per handle, adding while several arrays are published
  std::atomic<bool> stop{false};
  std::atomic<size_t> added{0};
  std::vector<std::thread> threads;
  for (int i = 0; i < 4; i++)
    threads.emplace_back([&, i]() {
      for (int n = 0; !stop; n++)
      {
        handles[i % 2]->addOneshotError("t" + std::to_string(i) + "-" + std::to_string(n));
        added++;
        std::this_thread::sleep_for(50us);
      }
    });
  const bool published_during_adds = waitForArrays(5);
  stop = true;
  for (auto& thread : threads)
    thread.join();
  ASSERT_TRUE(published_during_adds);

  // an array built after the adds carries what the earlier ones did not
  ASSERT_TRUE(waitForArrayStampedAfter(clock_->now()));

  std::map<std::string, int> seen;
  for (const auto& element : getReceivedMessages())
    for (const auto& error : element.errors)
      seen[error.description]++;

  ASSERT_EQ(seen.size(), added);
  for (const auto& [description, count] : seen)
    EXPECT_EQ(count, 1) << description;
}

//}

/* TEST: nodes of one process with the same topic share one publisher and one array //{ */

TEST_F(ErrorPublisherTest, nodes_with_the_same_topic_share_the_publisher)
{
  const std::string topic = node_->get_node_topics_interface()->resolve_topic_name("~/errors");
  const auto other_node = std::make_shared<rclcpp::Node>("other_node", rclcpp::NodeOptions().arguments({"--ros-args", "-r", "~/errors:=" + topic}));

  createPublisher();
  auto other = std::make_unique<ErrorPublisher>(other_node, other_node->get_clock(), "other_node", "test_component", rclcpp::Rate(50.0));
  EXPECT_EQ(node_->count_publishers(topic), 1u);

  const auto part = other->createComponent("part");
  std::this_thread::sleep_for(100ms);
  clearReceivedMessages();
  const auto start = clock_->now();
  ASSERT_TRUE(waitForArrayStampedAfter(start));

  std::vector<std::string> names;
  const auto shared_array = getArraysStampedAfter(start).front();
  for (const auto& element : shared_array.elements)
    names.push_back(element.source_node.node + "." + element.source_node.component);
  EXPECT_EQ(names, (std::vector<std::string>{"test_node.test_component", "other_node.test_component", "other_node.part"}));

  // the publisher outlives the ErrorPublisher that created it
  publisher_.reset();
  const auto after_reset = clock_->now();
  ASSERT_TRUE(waitForArrayStampedAfter(after_reset));
  const auto other_array = getArraysStampedAfter(after_reset).front();
  for (const auto& element : other_array.elements)
    EXPECT_EQ(element.source_node.node, "other_node");
}

//}

/* TEST: nodes of one process with different topics have their own publishers //{ */

TEST_F(ErrorPublisherTest, nodes_with_different_topics_do_not_share_the_publisher)
{
  createPublisher();
  const auto other_node = std::make_shared<rclcpp::Node>("other_node");
  const ErrorPublisher other(other_node, other_node->get_clock(), "other_node", "main", rclcpp::Rate(50.0));
  EXPECT_EQ(node_->count_publishers("/other_node/errors"), 1u);

  ASSERT_TRUE(waitForArrays(2));
  for (const auto& element : getReceivedMessages())
    EXPECT_EQ(element.source_node.node, "test_node");
}

//}

/* TEST: a node joining a running publisher is not published as healthy before it can report its errors //{ */

TEST_F(ErrorPublisherTest, joined_node_is_published_from_the_second_tick)
{
  createPublisher(rclcpp::Rate(5.0));
  ASSERT_TRUE(waitForArrays(1));
  std::this_thread::sleep_for(50ms); // joins well after the tick, so that the next one is less than a period away
  ErrorPublisher other(node_, clock_, "other_node", "main", rclcpp::Rate(5.0));
  const auto healthy = other.createComponent("healthy");
  const auto failed = other.createComponent("failed");
  failed->addOneshotError("err");
  clearReceivedMessages();
  ASSERT_TRUE(waitForArrays(2));

  const auto arrays = getReceivedArrays();
  ASSERT_EQ(arrays[0].elements.size(), 2u);
  EXPECT_EQ(arrays[0].elements[0].source_node.component, "test_component");
  EXPECT_EQ(arrays[0].elements[1].source_node.component, "failed");
  EXPECT_EQ(arrays[1].elements.size(), 4u);
}

//}

/* TEST: the same when the simulated time starts after the node joined, the timer then ticks twice at once //{ */

TEST_F(ErrorPublisherTest, joined_node_is_held_back_when_the_simulated_time_starts)
{
  const auto options = rclcpp::NodeOptions()
                           .arguments({"--ros-args", "-r", "~/errors:=" + std::string(sub_->get_topic_name())})
                           .parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  const auto first_node = std::make_shared<rclcpp::Node>("first_node", options);
  const auto other_node = std::make_shared<rclcpp::Node>("other_node", options);
  const auto clock_pub = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  ErrorPublisher first(first_node, first_node->get_clock(), "first_node", "main", rclcpp::Rate(1.0));
  ErrorPublisher other(other_node, other_node->get_clock(), "other_node", "main", rclcpp::Rate(1.0));

  // publishes the time until `count` arrays are received
  const auto wait_at = [&](const int32_t time_s, const size_t count) {
    rosgraph_msgs::msg::Clock msg;
    msg.clock.sec = time_s;
    for (int i = 0; i < 100; i++)
    {
      clock_pub->publish(msg);
      if (waitForArrays(count, 0.05))
        return true;
    }
    return false;
  };

  ASSERT_TRUE(wait_at(100, 2));
  ASSERT_TRUE(wait_at(101, 3));
  const auto arrays = getReceivedArrays();
  EXPECT_EQ(arrays[0].elements.size(), 1u);
  EXPECT_EQ(arrays[1].elements.size(), 1u);
  EXPECT_EQ(arrays[2].elements.size(), 2u);
}

//}

/* TEST: flushAndShutdown() publishes the errors of all components and exits //{ */

using ErrorPublisherDeathTest = ErrorPublisherTest;

TEST_F(ErrorPublisherDeathTest, flush_and_shutdown_publishes_and_exits)
{
  // the statement runs in a new process, which prints the errors it receives
  GTEST_FLAG_SET(death_test_style, "threadsafe");

  const auto flush = [this]() {
    createPublisher(rclcpp::Rate(0.01)); // too slow for the timer to publish the errors
    auto lat = publisher_->createComponent("lat");
    publisher_->addOneshotError("main err");
    lat->addOneshotError("lat err");

    // receives during the wait in flushAndShutdown()
    std::thread receiver([this]() {
      waitForArrays(1);
      for (const auto& element : getReceivedMessages())
        for (const auto& error : element.errors)
          std::cerr << element.source_node.component << ": " << error.description << ";";
    });
    lat->flushAndShutdown();
  };
  EXPECT_EXIT(flush(), ::testing::ExitedWithCode(1), "test_component: main err;lat: lat err;");
}

//}

/* TEST: flushAndShutdown() exits also when the simulated time is not running //{ */

TEST_F(ErrorPublisherDeathTest, flush_and_shutdown_exits_without_simulated_time)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");

  const auto flush = []() {
    // a different exit code if it does not exit in time
    std::thread([]() {
      std::this_thread::sleep_for(10s);
      std::_Exit(2);
    }).detach();

    const auto options = rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    const auto node = std::make_shared<rclcpp::Node>("sim_time_node", options);
    ErrorPublisher(node, node->get_clock(), "sim_time_node", "main").flushAndShutdown();
  };
  EXPECT_EXIT(flush(), ::testing::ExitedWithCode(1), "");
}

//}

/* TEST: the message of a second flushAndShutdown() still contains the errors of the first one //{ */

TEST_F(ErrorPublisherDeathTest, second_flush_and_shutdown_keeps_the_errors_of_the_first)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");

  const auto flush = [this]() {
    createPublisher(rclcpp::Rate(0.01));
    auto lat = publisher_->createComponent("lat");
    publisher_->addOneshotError("main err");

    std::thread second([&]() {
      std::this_thread::sleep_for(500ms);
      lat->addOneshotError("lat err");
      lat->flushAndShutdown();
    });
    std::thread receiver([this]() {
      if (!waitForArrays(2))
        return;
      for (const auto& element : getReceivedArrays()[1].elements)
        for (const auto& error : element.errors)
          std::cerr << element.source_node.component << ": " << error.description << ";";
    });
    publisher_->flushAndShutdown();
  };
  EXPECT_EXIT(flush(), ::testing::ExitedWithCode(1), "test_component: main err;lat: lat err;");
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
