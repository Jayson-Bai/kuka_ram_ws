from pathlib import Path


CENTER_NODE = Path(__file__).resolve().parents[1] / "src" / "center_node.cpp"
SYSTEM_MANAGER_NODE = Path(__file__).resolve().parents[1] / "src" / "system_manager_node.cpp"


def _source():
    return CENTER_NODE.read_text(encoding="utf-8")


def test_print_test_reset_clears_center_loader_before_next_dynamic_npz():
    src = _source()

    assert "print_test_cmd_sub_" in src
    assert '"/print_test/rsi_command"' in src
    assert "on_print_test_command(msg->data)" in src
    assert "void on_print_test_command(const std::string & cmd)" in src

    reset_block = src.split(
        "void on_print_test_command(const std::string & cmd)", 1
    )[1].split("void load_print_test_npz", 1)[0]
    assert 'cmd == "RESET"' in reset_block
    assert "queue_manager_->clear()" in reset_block
    assert "npz_loader_.reset()" in reset_block
    assert "queue_manager_.reset()" in reset_block
    assert "last_published_traj_seq_.reset()" in reset_block
    assert "timing_plan_pub_->publish(cleared)" in reset_block


def test_print_test_reset_clears_system_manager_queues_and_timing_cache():
    src = SYSTEM_MANAGER_NODE.read_text(encoding="utf-8")

    assert '"/print_test/rsi_command"' in src
    assert "awaiting_post_reset_seq_" in src
    assert "traj_queue_.clear()" in src
    assert "timing_plan_.reset()" in src
    assert "print_time_cache_valid_ = false" in src
    assert '"/planned_trajectory", rclcpp::QoS(2000).reliable()' in src
