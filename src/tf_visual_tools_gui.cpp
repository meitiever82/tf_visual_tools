/****************************************************************************************************
 *  Software License Agreement (BSD License)
 *
 *  Copyright 2017, Andy McEvoy
 *
 *  Redistribution and use in source and binary forms, with or without modification, are permitted
 *  provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice, this list of conditions
 *  and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice, this list of
 *  conditions and the following disclaimer in the documentation and/or other materials provided
 *  with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its contributors may be used to
 *  endorse or promote products derived from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
 *  IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
 *  FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *  CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
 *  IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 *  OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ****************************************************************************************************/
/*
 * Author(s) : Andy McEvoy ( mcevoy.andy@gmail.com )
 * Desc      : implementation of TFRemoteReceiver. See H file for documentation.
 * Created   : 09 - May - 2017
 */

/*
 * Copyright (c) 2025 Fraunhofer Institute for Integrated Circuits
 * Changes to project: Ported from ROS 1 to ROS 2
 * Author(s) : Gokhul Raj Ravikumar (gokhulraj6200@gmail.com)
 * Maintainer(s) : Sebastian Zarnack (sebastian.zarnack@iis.fraunhofer.de)
 * Created   : 2025 - April - 29
 */

#include <tf_visual_tools/tf_visual_tools_gui.hpp>

namespace tf_visual_tools
{
  std::vector<tf_data> active_tf_list_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> imarker_server_;
  interactive_markers::MenuHandler imarker_menu_handler_;

  TFVisualTools::TFVisualTools(QWidget *parent) : Panel(parent)
  {
    tab_widget_ = new QTabWidget;
    connect(tab_widget_, &QTabWidget::tabBarClicked, this, &TFVisualTools::updateTabData);

    new_create_tab_ = new createTFTab();
    tab_widget_->addTab(new_create_tab_, tr("Add / Remove"));

    new_manipulate_tab_ = new manipulateTFTab();
    tab_widget_->addTab(new_manipulate_tab_, tr("Manipulate"));
    new_create_tab_->manipulate_tab_ = new_manipulate_tab_;

    new_save_load_tab_ = new saveLoadTFTab();
    tab_widget_->addTab(new_save_load_tab_, tr("Save / Load"));
    new_save_load_tab_->create_tab_ = new_create_tab_;

    QScrollArea *scroll_area = new QScrollArea;
    scroll_area->setWidgetResizable(true);
    scroll_area->setWidget(tab_widget_);
    QVBoxLayout *main_layout = new QVBoxLayout;
    main_layout->addWidget(scroll_area);
    setLayout(main_layout);
  }

  void TFVisualTools::onInitialize()
  {

    node_ptr_ = getDisplayContext()->getRosNodeAbstraction().lock();
    rclcpp::Node::SharedPtr node = node_ptr_->get_raw_node();

    imarker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
        "tf_visual_tools_imarkers", node);
    rclcpp::sleep_for(std::chrono::milliseconds(250));
    updateTabData(0);
  }

  void TFVisualTools::updateTabData(int index)
  {
    new_manipulate_tab_->updateTFList();
    new_create_tab_->updateFromList();

    if (index == 1) // manipulate tab selected.
    {
      new_manipulate_tab_->setFocus();
    }
  }

  createTFTab::createTFTab(QWidget *parent) : QWidget(parent)
  {
    menu_handler_set_ = false;

    // TF controls
    QLabel *from_label = new QLabel(tr("from:"));
    QLabel *to_label = new QLabel(tr("to:"));

    from_ = new QComboBox;
    from_->setEditable(true);
    from_->lineEdit()->setPlaceholderText("Add new or select existing");
    // from_->addItem(tr("Select existing or add new TF"));
    connect(from_, SIGNAL(editTextChanged(const QString &)), this, SLOT(fromTextChanged(const QString &)));

    to_ = new QLineEdit;
    to_->setPlaceholderText("to TF");
    connect(to_, SIGNAL(textChanged(const QString &)), this, SLOT(toTextChanged(const QString &)));

    add_imarker_ = new QCheckBox("i marker?", this);
    add_imarker_->setCheckState(Qt::Unchecked);

    add_imarker_menu_ = new QCheckBox("menus?", this);
    add_imarker_menu_->setCheckState(Qt::Unchecked);

    create_tf_btn_ = new QPushButton(this);
    create_tf_btn_->setText("Create TF");
    connect(create_tf_btn_, SIGNAL(clicked()), this, SLOT(createNewTF()));

    remove_tf_btn_ = new QPushButton(this);
    remove_tf_btn_->setText("Remove TF");
    connect(remove_tf_btn_, SIGNAL(clicked()), this, SLOT(removeTF()));

    active_tfs_ = new QComboBox;
    active_tfs_->addItem(tr("Select TF to delete"));

    // Layout
    QGroupBox *add_section = new QGroupBox(tr("Add TF"));

    QHBoxLayout *from_row = new QHBoxLayout;
    from_row->addWidget(from_label);
    from_row->addWidget(from_);

    QHBoxLayout *to_row = new QHBoxLayout;
    to_row->addWidget(to_label);
    to_row->addWidget(to_);

    QHBoxLayout *create_row = new QHBoxLayout;
    create_row->addWidget(add_imarker_);
    create_row->addWidget(add_imarker_menu_);
    create_row->addWidget(create_tf_btn_);

    QHBoxLayout *remove_row = new QHBoxLayout;
    remove_row->addWidget(active_tfs_);
    remove_row->addWidget(remove_tf_btn_);

    QVBoxLayout *add_controls = new QVBoxLayout;
    add_controls->addLayout(from_row);
    add_controls->addLayout(to_row);
    add_controls->addLayout(create_row);
    add_section->setLayout(add_controls);

    QGroupBox *remove_section = new QGroupBox(tr("Remove TF"));

    QVBoxLayout *remove_controls = new QVBoxLayout;
    remove_controls->addLayout(remove_row);
    remove_section->setLayout(remove_controls);

    QVBoxLayout *main_layout = new QVBoxLayout;
    main_layout->addWidget(add_section);
    main_layout->addWidget(remove_section);
    setLayout(main_layout);

    id_ = 0;

    this->setFocus();

    remote_receiver_ = &TFRemoteReceiver::getInstance();
  }

  void createTFTab::createNewTF()
  {
    RCLCPP_DEBUG(rclcpp::get_logger("createNewTF"), "create new TF button pressed.");
    RCLCPP_DEBUG(rclcpp::get_logger("createNewTF"), "from:to = %s:%s", from_tf_name_.c_str(), to_tf_name_.c_str());

    // create new tf
    tf_data new_tf;
    new_tf.id_ = id_++;
    new_tf.from_ = from_tf_name_;
    new_tf.to_ = to_tf_name_;
    if (new_tf.from_.empty() || new_tf.to_.empty() || new_tf.from_ == new_tf.to_)
    {
      QMessageBox::warning(this, tr("Invalid TF"), tr("Parent and child frames must be non-empty and different."));
      return;
    }
    for (const auto &tf : active_tf_list_)
    {
      if (tf.from_ == new_tf.from_ && tf.to_ == new_tf.to_)
      {
        QMessageBox::warning(this, tr("Duplicate TF"), tr("This parent/child pair is already managed."));
        return;
      }
    }
    new_tf.publishing_enabled_ = false;
    for (std::size_t i = 0; i < 6; i++)
    {
      new_tf.values_[i] = 0.0;
    }
    std::string text = std::to_string(new_tf.id_) + ": " + new_tf.from_ + "-" + new_tf.to_;
    new_tf.name_ = QString::fromStdString(text);

    // interactive marker
    new_tf.imarker_ = false;
    if (add_imarker_->isChecked())
    {
      new_tf.imarker_ = true;
      RCLCPP_DEBUG(rclcpp::get_logger("createNewTF"), "imarker = %d", new_tf.imarker_);
      createNewIMarker(new_tf, add_imarker_menu_->isChecked());
    }
    active_tf_list_.push_back(new_tf);

    // repopulate dropdown box
    active_tfs_->clear();
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      active_tfs_->addItem(active_tf_list_[i].name_);
    }

    updateFromList();
  }

  void createTFTab::createNewIMarker(tf_data new_tf, bool has_menu)
  {
    // create a box to visualize the marker
    visualization_msgs::msg::Marker marker;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;
    marker.color.r = 0.5;
    marker.color.g = 0.5;
    marker.color.b = 0.5;
    marker.color.a = 1.0;

    visualization_msgs::msg::InteractiveMarker int_marker;
    int_marker.header.frame_id = new_tf.from_;
    int_marker.scale = 0.25;
    int_marker.name = new_tf.name_.toStdString();

    visualization_msgs::msg::InteractiveMarkerControl box_control;
    box_control.always_visible = true;
    box_control.markers.push_back(marker);
    box_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D;
    int_marker.controls.push_back(box_control);

    // create the handles to control individual dofs
    visualization_msgs::msg::InteractiveMarkerControl control;
    control.orientation.w = 1;
    control.orientation.x = 1;
    control.orientation.y = 0;
    control.orientation.z = 0;
    control.name = "rotate_x";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
    int_marker.controls.push_back(control);
    control.name = "move_x";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    control.orientation.w = 1;
    control.orientation.x = 0;
    control.orientation.y = 1;
    control.orientation.z = 0;
    control.name = "rotate_y";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
    int_marker.controls.push_back(control);
    control.name = "move_y";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    control.orientation.w = 1;
    control.orientation.x = 0;
    control.orientation.y = 0;
    control.orientation.z = 1;
    control.name = "rotate_z";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
    int_marker.controls.push_back(control);
    control.name = "move_z";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    imarker_server_->insert(int_marker);
    imarker_server_->setCallback(int_marker.name,
                                 [this](const std::shared_ptr<const visualization_msgs::msg::InteractiveMarkerFeedback> &feedback)
                                 {
                                   this->processIMarkerFeedback(feedback);
                                 });
    if (has_menu && !menu_handler_set_)
    {
      QString filters("rviz tf files (*.tf);;All files (*.*)");
      QString default_filter("rviz tf files (*.tf)");

      std::string pkg_path = ament_index_cpp::get_package_share_directory("tf_visual_tools") + "/config"; // For ROS 2, use `ament_index_cpp`

      QString directory =
          QFileDialog::getOpenFileName(0, "Load TF Menu File", QString::fromStdString(pkg_path), filters, &default_filter);

      if (directory.length() == 0)
      {
        menu_handler_set_ = true;
        RCLCPP_WARN(rclcpp::get_logger("createNewIMarker"), "iMarker menu creation canceled. Not creating iMarker menus.");
        return;
      }

      std::string full_load_path;
      full_load_path = directory.toStdString();

      std::ifstream in_file(full_load_path);
      std::string line;
      int menu_idx = 1;

      if (in_file.is_open())
      {
        while (std::getline(in_file, line))
        {
          // skip comments
          boost::trim(line);
          if (line.find("#") != std::string::npos)
          {
            continue;
          }

          int result;
          int num_sub_menus;
          char menu_name[256];
          std::string menu_str;
          std::string sub_menu_str;

          interactive_markers::MenuHandler::EntryHandle sub_menu_handle;

          result = sscanf(line.c_str(), "%d, %[^\t\n\r]s", &num_sub_menus, menu_name);

          if (result == 2)
          {

            if (num_sub_menus == 0)
            {
              imarker_menu_handler_.insert(menu_name, std::bind(&createTFTab::processIMarkerFeedback, this, std::placeholders::_1));
              menu_str = menu_name;
              remote_receiver_->addIMarkerMenuPub(menu_idx, menu_str);
              menu_idx++;
            }
            else
            {
              sub_menu_handle = imarker_menu_handler_.insert(menu_name);
              menu_str = menu_name;
              menu_idx++;
            }
          }
          else
          {
            RCLCPP_WARN(rclcpp::get_logger("createNewIMarker"), "skipping mal-formed line: %s", line.c_str());
          }

          for (int i = 0; i < num_sub_menus; i++)
          {
            std::getline(in_file, line);
            result = sscanf(line.c_str(), "%[^\t\n\r]s", menu_name);

            if (result == 1)
            {
              imarker_menu_handler_.insert(sub_menu_handle, menu_name, std::bind(&createTFTab::processIMarkerFeedback, this, std::placeholders::_1));
              sub_menu_str = menu_name;
              remote_receiver_->addIMarkerMenuPub(menu_idx, menu_str + "_" + sub_menu_str);
              menu_idx++;
            }
          }
        }
      }
      menu_handler_set_ = true;
    }

    if (has_menu)
      imarker_menu_handler_.apply(*imarker_server_, int_marker.name);

    imarker_server_->applyChanges();
  }

  void createTFTab::processIMarkerFeedback(
      const std::shared_ptr<const visualization_msgs::msg::InteractiveMarkerFeedback> &feedback)
  {
    // Convert marker name from std::string to QString
    QString imarker_name = QString::fromStdString(feedback->marker_name);

    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      if (active_tf_list_[i].name_ == imarker_name)
      {
        manipulateTFTab::updateTFValues(i, feedback->pose);
        manipulate_tab_->updateTFList();
        if (active_tf_list_[i].publishing_enabled_)
          remote_receiver_->updateTF(active_tf_list_[i].getTFMsg());
        break;
      }
    }

    if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MENU_SELECT)
    {
      remote_receiver_->publishIMarkerMenuSelection(feedback->menu_entry_id);
    }
  }

  void createTFTab::updateFromList()
  {
    // give tf a chance to update
    rclcpp::sleep_for(std::chrono::milliseconds(250));

    active_tfs_->clear();
    for (const auto &tf : active_tf_list_)
      active_tfs_->addItem(tf.name_);

    // update from list
    from_->clear();
    from_->lineEdit()->setPlaceholderText("Add new or select existing");
    std::vector<std::string> names = remote_receiver_->getTFNames();
    for (std::size_t i = 0; i < names.size(); i++)
    {
      from_->addItem(tr(names[i].c_str()));
    }
  }

  geometry_msgs::msg::TransformStamped tf_data::getTFMsg()
  {
    geometry_msgs::msg::TransformStamped msg;

    msg.header.frame_id = from_;
    msg.header.stamp = rclcpp::Clock().now(); // ROS 2 time API
    msg.child_frame_id = to_;

    msg.transform.translation.x = values_[0];
    msg.transform.translation.y = values_[1];
    msg.transform.translation.z = values_[2];

    tf2::Quaternion q;
    constexpr double deg_to_rad = M_PI / 180.0;
    q.setRPY(values_[3] * deg_to_rad, values_[4] * deg_to_rad, values_[5] * deg_to_rad);

    msg.transform.rotation.x = q.x();
    msg.transform.rotation.y = q.y();
    msg.transform.rotation.z = q.z();
    msg.transform.rotation.w = q.w();

    return msg;
  }

  void createTFTab::removeTF()
  {
    // find tf and remove from list
    std::string tf_id = active_tfs_->currentText().toStdString();
    RCLCPP_DEBUG(rclcpp::get_logger("removeTF"), "remove TF: %d, %s", active_tfs_->currentIndex(), tf_id.c_str());
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      if (active_tf_list_[i].name_ == active_tfs_->currentText())
      {
        RCLCPP_DEBUG(rclcpp::get_logger("removeTF"), "remove index = %ld", i);
        remote_receiver_->removeTF(active_tf_list_[i].getTFMsg());
        active_tf_list_.erase(active_tf_list_.begin() + i);
        break;
      }
    }

    // repopulate dropdown lists
    active_tfs_->clear();
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      active_tfs_->addItem(active_tf_list_[i].name_);
    }

    // update from list
    from_->clear();
    from_->lineEdit()->setPlaceholderText("Add new or select existing");
    std::list<std::string> names;
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      names.push_back(active_tf_list_[i].from_);
      names.push_back(active_tf_list_[i].to_);
    }

    names.sort();
    names.unique();

    // Populate 'from' list
    for (const auto &name : names)
    {
      from_->addItem(QString::fromStdString(name));
    }
  }

  void createTFTab::fromTextChanged(QString text)
  {
    from_tf_name_ = text.toStdString();
  }

  void createTFTab::toTextChanged(QString text)
  {
    to_tf_name_ = text.toStdString();
  }

  manipulateTFTab::manipulateTFTab(QWidget *parent) : QWidget(parent)
  {
    QLabel *tf_label = new QLabel(tr("tf:"));
    active_tfs_ = new QComboBox;
    active_tfs_->addItem(tr("Select TF"));
    connect(active_tfs_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &manipulateTFTab::setQLineValues);

    import_parent_ = new QComboBox;
    import_parent_->setEditable(true);
    import_parent_->lineEdit()->setText("base_link");
    import_child_ = new QLineEdit;
    import_child_->setPlaceholderText("child frame");
    import_btn_ = new QPushButton(tr("Import direct TF (read only)"));
    connect(import_btn_, &QPushButton::clicked, this, &manipulateTFTab::importExistingTF);

    QGroupBox *import_section = new QGroupBox(tr("Existing TF calibration"));
    QHBoxLayout *import_row = new QHBoxLayout;
    import_row->addWidget(new QLabel(tr("Parent:")));
    import_row->addWidget(import_parent_);
    import_row->addWidget(new QLabel(tr("Child:")));
    import_row->addWidget(import_child_);
    import_row->addWidget(import_btn_);
    QHBoxLayout *load_row = new QHBoxLayout;
    QLabel *warning = new QLabel(tr("Import a direct parent/child edge. Values stay local until publishing is enabled."));
    warning->setWordWrap(true);
    load_row->addWidget(warning);
    QVBoxLayout *import_layout = new QVBoxLayout;
    import_layout->addLayout(import_row);
    import_layout->addLayout(load_row);
    import_section->setLayout(import_layout);

    QLabel *xyz_delta_label = new QLabel(QChar(0x0394) + tr("xyz (m):")); // 0x0394 = delta symbol
    xyz_delta_box_ = new QLineEdit;
    xyz_delta_box_->setText("0.005");
    xyz_delta_ = 0.005;
    connect(xyz_delta_box_, SIGNAL(textChanged(const QString &)), this, SLOT(setXYZDelta(const QString &)));

    QLabel *rpy_delta_label = new QLabel(QChar(0x0394) + tr("rpy (deg):"));
    rpy_delta_box_ = new QLineEdit;
    rpy_delta_box_->setText("0.1");
    rpy_delta_ = 0.1;
    connect(rpy_delta_box_, SIGNAL(textChanged(const QString &)), this, SLOT(setRPYDelta(const QString &)));

    QGroupBox *tf_ctrl_section = new QGroupBox(tr("Manipulate TF"));

    QHBoxLayout *tf_row = new QHBoxLayout;
    tf_row->addWidget(tf_label);
    tf_row->addWidget(active_tfs_);

    QHBoxLayout *delta_row = new QHBoxLayout;
    delta_row->addWidget(xyz_delta_label);
    delta_row->addWidget(xyz_delta_box_);
    delta_row->addWidget(rpy_delta_label);
    delta_row->addWidget(rpy_delta_box_);

    QVBoxLayout *tf_controls = new QVBoxLayout;
    tf_controls->addLayout(tf_row);
    tf_controls->addLayout(delta_row);
    tf_ctrl_section->setLayout(tf_controls);

    // Set up xyr rpy increment controls
    QLabel *xyz_label = new QLabel(tr("xyz (m)"));
    xyz_label->setAlignment(Qt::AlignCenter);

    QLabel *rpy_label = new QLabel(tr("rpy (deg)"));
    rpy_label->setAlignment(Qt::AlignCenter);

    // create +/- buttons and line edit control for each dof
    QHBoxLayout *increment_controls[6];

    for (std::size_t i = 0; i < 6; i++)
    {
      QPushButton *minus = new QPushButton;
      minus->setText("-");
      minus->setProperty("sign", -1.0);
      minus->setProperty("dof", (int)i);
      minus->setMinimumWidth(25);
      connect(minus, SIGNAL(clicked()), this, SLOT(incrementDOF()));

      QLineEdit *value = new QLineEdit;
      value->setText("0.0");
      value->setProperty("dof", (int)i);
      dof_qline_edits_.push_back(value);
      value->setValidator(new QDoubleValidator(value));
      // Do not turn intermediate text such as '-' or an empty field into 0.
      connect(dof_qline_edits_[i], &QLineEdit::editingFinished,
              this, &manipulateTFTab::editTFTextValue);

      QPushButton *plus = new QPushButton;
      plus->setText("+");
      plus->setProperty("sign", 1.0);
      plus->setProperty("dof", (int)i);
      plus->setMinimumWidth(25);
      connect(plus, SIGNAL(clicked()), this, SLOT(incrementDOF()));

      increment_controls[i] = new QHBoxLayout;
      increment_controls[i]->addWidget(minus);
      increment_controls[i]->addWidget(value);
      increment_controls[i]->addWidget(plus);
    }

    QVBoxLayout *xyz_controls = new QVBoxLayout;
    xyz_controls->addWidget(xyz_label);
    xyz_controls->addLayout(increment_controls[0]);
    xyz_controls->addLayout(increment_controls[1]);
    xyz_controls->addLayout(increment_controls[2]);

    QVBoxLayout *rpy_controls = new QVBoxLayout;
    rpy_controls->addWidget(rpy_label);
    rpy_controls->addLayout(increment_controls[3]);
    rpy_controls->addLayout(increment_controls[4]);
    rpy_controls->addLayout(increment_controls[5]);

    QHBoxLayout *controls = new QHBoxLayout;
    controls->addLayout(xyz_controls);
    controls->addLayout(rpy_controls);

    // set main layout
    QVBoxLayout *main_layout = new QVBoxLayout;
    main_layout->addWidget(tf_ctrl_section);
    main_layout->addLayout(controls);
    setLayout(main_layout);
    enable_publishing_btn_ = new QPushButton(tr("Enable publishing (vehicle stationary)"));
    enable_publishing_btn_->setCheckable(true);
    enable_publishing_btn_->setStyleSheet("QPushButton:checked { background-color: #a33; color: white; }");
    connect(enable_publishing_btn_, &QPushButton::toggled, this, &manipulateTFTab::setPublishingEnabled);
    publishing_status_ = new QLabel(tr("Read only: values are local until Enable publishing is checked."));
    publishing_status_->setWordWrap(true);
    main_layout->insertWidget(0, import_section);
    main_layout->addWidget(enable_publishing_btn_);
    main_layout->addWidget(publishing_status_);
    main_layout->addStretch();

    remote_receiver_ = &TFRemoteReceiver::getInstance();
  }

  void manipulateTFTab::importExistingTF()
  {
    const std::string parent = import_parent_->currentText().trimmed().toStdString();
    const std::string child = import_child_->text().trimmed().toStdString();
    if (parent.empty() || child.empty() || parent == child)
    {
      QMessageBox::warning(this, tr("Invalid TF"), tr("Parent and child frames must be non-empty and different."));
      return;
    }
    geometry_msgs::msg::TransformStamped transform;
    std::string error;
    if (!remote_receiver_->lookupTransform(parent, child, transform, error))
    {
      QMessageBox::warning(this, tr("TF not available"), QString::fromStdString(error));
      return;
    }
    if (transform.header.frame_id != parent || transform.child_frame_id != child)
    {
      QMessageBox::warning(this, tr("Indirect TF"),
          tr("This is a composed transform. Enter its actual direct parent and child frames."));
      return;
    }
    if (std::abs(tf2::Quaternion(transform.transform.rotation.x, transform.transform.rotation.y,
                                 transform.transform.rotation.z, transform.transform.rotation.w).length2() - 1.0) > 1e-3)
    {
      QMessageBox::warning(this, tr("Invalid TF"), tr("The transform contains a non-unit rotation quaternion."));
      return;
    }
    for (const auto &tf : active_tf_list_)
    {
      if (tf.from_ == parent && tf.to_ == child)
      {
        QMessageBox::information(this, tr("Already imported"), tr("This TF is already in the Manipulate list."));
        return;
      }
    }

    tf_data tf;
    tf.id_ = active_tf_list_.size();
    tf.from_ = parent;
    tf.to_ = child;
    tf.imarker_ = false;
    tf.imported_ = true;
    tf.publishing_enabled_ = false;
    tf.values_[0] = transform.transform.translation.x;
    tf.values_[1] = transform.transform.translation.y;
    tf.values_[2] = transform.transform.translation.z;
    tf2::Quaternion q;
    tf2::fromMsg(transform.transform.rotation, q);
    tf2::Matrix3x3(q).getRPY(tf.values_[3], tf.values_[4], tf.values_[5]);
    for (int i = 3; i < 6; ++i)
      tf.values_[i] *= 180.0 / M_PI;
    tf.name_ = QString::fromStdString(parent + " -> " + child);
    active_tf_list_.push_back(tf);
    updateTFList();
    active_tfs_->setCurrentIndex(active_tfs_->count() - 1);
    setQLineValues(active_tfs_->currentIndex());
  }

  void manipulateTFTab::setPublishingEnabled(bool enabled)
  {
    const int index = active_tfs_->currentIndex();
    if (index < 0 || index >= static_cast<int>(active_tf_list_.size()))
    {
      enable_publishing_btn_->setChecked(false);
      return;
    }
    if (enabled)
    {
      const auto &selected_tf = active_tf_list_[index];
      if (remote_receiver_->calibrationProxyAvailable() && !selected_tf.imported_)
      {
        QMessageBox::warning(this, tr("Unknown TF"),
            tr("In proxy mode, import an existing parent -> child TF or load a complete snapshot first."));
        enable_publishing_btn_->setChecked(false);
        return;
      }
      const bool proxy = remote_receiver_->calibrationProxyAvailable();
      const auto answer = QMessageBox::warning(this, tr("Confirm TF publishing"),
          proxy ? tr("Only continue while stationary with the isolated proxy active. Continue?")
                : tr("Keep the vehicle stationary. TFVisualTools continuously publishes this adjustment at 50 Hz "
                     "without stopping or changing the original publisher. Continue?"),
          QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
      if (answer != QMessageBox::Yes)
      {
        enable_publishing_btn_->setChecked(false);
        return;
      }
    }
    auto &tf = active_tf_list_[index];
    tf.publishing_enabled_ = enabled;
    if (enabled)
      remote_receiver_->enableTF(tf.getTFMsg());
    else
      remote_receiver_->removeTF(tf.getTFMsg());
    refreshPublishingControls();
  }

  void manipulateTFTab::refreshPublishingControls()
  {
    const int index = active_tfs_->currentIndex();
    const bool valid = index >= 0 && index < static_cast<int>(active_tf_list_.size());
    enable_publishing_btn_->setEnabled(valid);
    const bool enabled = valid && active_tf_list_[index].publishing_enabled_;
    QSignalBlocker blocker(enable_publishing_btn_);
    enable_publishing_btn_->setChecked(enabled);
    if (valid && active_tf_list_[index].imported_ && !enabled && remote_receiver_->calibrationProxyAvailable())
      publishing_status_->setText(tr("Read only: original TF is forwarded unchanged (when proxy is active). Values are local."));
    else
      publishing_status_->setText(enabled ? tr("Publishing this adjustment continuously at 50 Hz; original vehicle nodes are unchanged.") :
                                          tr("Read only: values are local until Enable publishing is checked."));
  }

  void manipulateTFTab::updateTFList()
  {
    active_tfs_->clear();
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      active_tfs_->addItem(active_tf_list_[i].name_);
    }
    active_tfs_->setCurrentIndex(active_tfs_->count() > 0 ? 0 : -1);
    setQLineValues(active_tfs_->currentIndex());
  }

  void manipulateTFTab::setQLineValues(int)
  {
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      if (active_tf_list_[i].name_ == active_tfs_->currentText())
      {
        for (std::size_t j = 0; j < 6; j++)
        {
          double value = active_tf_list_[i].values_[j];
          dof_qline_edits_[j]->setText(QString::number(value, 'f', j > 2 ? 6 : 9));
        }
        break;
      }
    }
    refreshPublishingControls();
  }

  void manipulateTFTab::editTFTextValue()
  {
    auto *edit = qobject_cast<QLineEdit *>(sender());
    if (!edit)
      return;
    bool valid = false;
    const double value = edit->text().toDouble(&valid);
    if (!valid)
    {
      setQLineValues(active_tfs_->currentIndex());
      return;
    }
    const int dof = edit->property("dof").toInt();
    updateTFValues(dof, value);
  }

  void manipulateTFTab::incrementDOF()
  {
    int dof = (sender()->property("dof")).toInt();
    double sign = (sender()->property("sign")).toDouble();

    incrementDOF(dof, sign);
  }

  void manipulateTFTab::incrementDOF(int dof, double sign)
  {
    double value = dof_qline_edits_[dof]->text().toDouble();

    if (dof == 0 || dof == 1 || dof == 2)
      value += (double)sign * xyz_delta_;
    else
      value += (double)sign * rpy_delta_;

    dof_qline_edits_[dof]->setText(QString::number(value));
    updateTFValues(dof, value);
  }

  void manipulateTFTab::updateTFValues(int idx, geometry_msgs::msg::Pose pose)
  {
    // Update position
    active_tf_list_[idx].values_[0] = pose.position.x;
    active_tf_list_[idx].values_[1] = pose.position.y;
    active_tf_list_[idx].values_[2] = pose.position.z;

    double rad_to_deg = 180.0 / M_PI; // Use M_PI constant

    // Use the same tf2 convention as import, editing and export.
    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q); // Convert to tf2::Quaternion
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    // Update Euler angles (in degrees)
    active_tf_list_[idx].values_[3] = roll * rad_to_deg;
    active_tf_list_[idx].values_[4] = pitch * rad_to_deg;
    active_tf_list_[idx].values_[5] = yaw * rad_to_deg;
  }

  void manipulateTFTab::updateTFValues(int dof, double value)
  {
    for (std::size_t i = 0; i < active_tf_list_.size(); i++)
    {
      if (active_tf_list_[i].name_ == active_tfs_->currentText())
      {
        RCLCPP_DEBUG_STREAM(rclcpp::get_logger("updateTFValues"), "name_ = " << active_tf_list_[i].name_.toStdString());
        active_tf_list_[i].values_[dof] = value;
        for (std::size_t j = 0; j < 6; j++)
        {
          // RCLCPP_DEBUG_STREAM(rclcpp::get_logger("updateTFValues"), j << " = " << active_tf_list_[i].values_[j]);
        }

        // Prepare TransformStamped message for ROS2
        geometry_msgs::msg::TransformStamped tf_msg = active_tf_list_[i].getTFMsg();

        // Check if the interactive marker exists and update its pose
        if (active_tf_list_[i].imarker_)
        {
          RCLCPP_DEBUG_STREAM(rclcpp::get_logger("updateTFValues"), "update imarker pose...");

          geometry_msgs::msg::Pose imarker_pose;
          imarker_pose.position.x = tf_msg.transform.translation.x;
          imarker_pose.position.y = tf_msg.transform.translation.y;
          imarker_pose.position.z = tf_msg.transform.translation.z;
          imarker_pose.orientation = tf_msg.transform.rotation;

          // Update the interactive marker pose in ROS2
          imarker_server_->setPose(active_tf_list_[i].name_.toStdString(), imarker_pose);
          imarker_server_->applyChanges();
        }

        if (active_tf_list_[i].publishing_enabled_)
          remote_receiver_->updateTF(tf_msg);
        break;
      }
    }
  }

  void manipulateTFTab::setXYZDelta(QString text)
  {
    double xyz_delta = text.toDouble();

    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("set_xyz_delta"), "text = " << text.toStdString() << ", value = " << xyz_delta);

    setXYZDelta(xyz_delta);
  }

  void manipulateTFTab::setXYZDelta(double xyz_delta)
  {
    xyz_delta_ = xyz_delta;

    if (std::abs(xyz_delta_) > MAX_XYZ_DELTA)
    {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("setXYZDelta"), "Tried to set XYZ delta outside of limits. (+/-" << MAX_XYZ_DELTA << ")");
      xyz_delta_ > 0 ? xyz_delta_ = MAX_XYZ_DELTA : xyz_delta_ = -1.0 * MAX_XYZ_DELTA;
      QString value = QString::number(xyz_delta_);
      xyz_delta_box_->setText(value);
    }

    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("set_xyz_delta"), "setting xyz_delta_ = " << xyz_delta_);
  }

  void manipulateTFTab::setRPYDelta(QString text)
  {
    double rpy_delta = text.toDouble();

    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("set_rpy_delta"), "text = " << text.toStdString() << ", value = " << rpy_delta);

    setRPYDelta(rpy_delta);
  }

  void manipulateTFTab::setRPYDelta(double rpy_delta)
  {
    rpy_delta_ = rpy_delta;

    if (std::abs(rpy_delta_) > MAX_RPY_DELTA)
    {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("setRPYDelta"), "Tried to set RPY delta outside of limits. (+/-" << MAX_RPY_DELTA << ")");
      rpy_delta_ > 0 ? rpy_delta_ = MAX_RPY_DELTA : rpy_delta_ = -1.0 * MAX_RPY_DELTA;
      QString value = QString::number(rpy_delta_);
      rpy_delta_box_->setText(value);
    }

    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("set_rpy_delta"), "setting rpy_delta_ = " << rpy_delta_);
  }

  void manipulateTFTab::keyPressEvent(QKeyEvent *event)
  {

    double xyz_delta = 0.01;
    double rpy_delta = 1.0; // degrees

    switch (event->key())
    {
    case Qt::Key_A:
      incrementDOF(0, 1.0);
      break;
    case Qt::Key_Q:
      incrementDOF(0, -1.0);
      break;
    case Qt::Key_W:
      incrementDOF(1, 1.0);
      break;
    case Qt::Key_S:
      incrementDOF(1, -1.0);
      break;
    case Qt::Key_E:
      incrementDOF(2, 1.0);
      break;
    case Qt::Key_D:
      incrementDOF(2, -1.0);
      break;
    case Qt::Key_R:
      incrementDOF(3, 1.0);
      break;
    case Qt::Key_F:
      incrementDOF(3, -1.0);
      break;
    case Qt::Key_T:
      incrementDOF(4, 1.0);
      break;
    case Qt::Key_G:
      incrementDOF(4, -1.0);
      break;
    case Qt::Key_Y:
      incrementDOF(5, 1.0);
      break;
    case Qt::Key_H:
      incrementDOF(5, -1.0);
      break;
    case Qt::Key_U:
      xyz_delta = 0.1;
      rpy_delta = 5.0; // degrees
      xyz_delta_box_->setText(QString::number(xyz_delta));
      rpy_delta_box_->setText(QString::number(rpy_delta));
      setXYZDelta(xyz_delta);
      setRPYDelta(rpy_delta);
      break;
    case Qt::Key_I:
      xyz_delta = 0.01;
      rpy_delta = 1.0; // degrees
      xyz_delta_box_->setText(QString::number(xyz_delta));
      rpy_delta_box_->setText(QString::number(rpy_delta));
      setXYZDelta(xyz_delta);
      setRPYDelta(rpy_delta);
      break;
    case Qt::Key_O:
      xyz_delta = 0.001;
      rpy_delta = 0.5; // degrees
      xyz_delta_box_->setText(QString::number(xyz_delta));
      rpy_delta_box_->setText(QString::number(rpy_delta));
      setXYZDelta(xyz_delta);
      setRPYDelta(rpy_delta);
      break;
    default:
      RCLCPP_DEBUG(rclcpp::get_logger("manipulateTFTab"), "undefined key pressed");
      break;
    }
  }

  saveLoadTFTab::saveLoadTFTab(QWidget *parent) : QWidget(parent)
  {
    load_btn_ = new QPushButton(tr("Load TFs from File"), this);
    connect(load_btn_, SIGNAL(clicked()), this, SLOT(load()));

    save_btn_ = new QPushButton(tr("Save TFs to File"), this);
    connect(save_btn_, SIGNAL(clicked()), this, SLOT(save()));

    QGroupBox *file_section = new QGroupBox(tr("Save/Load TF Files"));

    QVBoxLayout *file_layout = new QVBoxLayout;
    file_layout->addWidget(load_btn_);
    file_layout->addWidget(save_btn_);

    file_section->setLayout(file_layout);

    QVBoxLayout *main_layout = new QVBoxLayout;
    main_layout->addWidget(file_section);
    setLayout(main_layout);

    remote_receiver_ = &TFRemoteReceiver::getInstance();
  }

  void saveLoadTFTab::load()
  {
    QString filters("rviz tf files (*.tf);;All files (*.*)");
    QString default_filter("rviz tf files (*.tf)");

    std::string pkg_path = ament_index_cpp::get_package_share_directory("tf_visual_tools") + "/config";

    QString directory =
        QFileDialog::getOpenFileName(0, "Load TF File", QString::fromStdString(pkg_path), filters, &default_filter);

    if (directory.length() == 0)
      return;
    if (!remote_receiver_->calibrationProxyAvailable())
    {
      std::ifstream in_file(directory.toStdString());
      if (!in_file)
      {
        QMessageBox::warning(this, tr("Load failed"), tr("Unable to open the selected TF file."));
        return;
      }
      imarker_server_->clear();
      imarker_server_->applyChanges();
      active_tf_list_.clear();
      std::string line;
      while (std::getline(in_file, line))
      {
        if (line.empty() || line[0] == '#')
          continue;
        std::istringstream stream(line);
        tf_data tf;
        std::string marker;
        if (!(stream >> tf.id_ >> tf.from_ >> tf.to_ >> tf.imarker_ >> marker))
          continue;
        bool valid = true;
        for (double &value : tf.values_)
          valid = valid && static_cast<bool>(stream >> value);
        if (!valid || tf.from_.empty() || tf.to_.empty() || tf.from_ == tf.to_)
          continue;
        tf.name_ = QString::fromStdString(tf.from_ + " -> " + tf.to_);
        tf.publishing_enabled_ = false;
        tf.imported_ = false;
        active_tf_list_.push_back(tf);
        remote_receiver_->createTF(active_tf_list_.back().getTFMsg());
        if (tf.imarker_)
          create_tab_->createNewIMarker(tf, false);
      }
      create_tab_->updateFromList();
      create_tab_->manipulate_tab_->updateTFList();
      return;
    }
    const auto answer = QMessageBox::warning(this, tr("Load complete TF tree"),
        tr("This validates the entire current TF tree and enables overrides saved as modified. "
           "Only continue while stationary with the isolated proxy active. Continue?"),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes)
      return;
    tf_visual_tools::srv::Snapshot::Response response;
    if (!remote_receiver_->snapshot("load", directory.toStdString(), response))
    {
      QMessageBox::warning(this, tr("Load failed"), QString::fromStdString(response.message));
      return;
    }
    const std::size_t count = response.effective.size();
    if (response.original.size() != count || response.is_static.size() != count ||
        response.modified.size() != count)
    {
      QMessageBox::critical(this, tr("Load failed"), tr("Proxy returned an inconsistent TF snapshot."));
      return;
    }
    imarker_server_->clear();
    imarker_server_->applyChanges();
    active_tf_list_.clear();
    for (std::size_t i = 0; i < count; ++i)
    {
      tf_data tf;
      tf.id_ = i;
      tf.from_ = response.effective[i].header.frame_id;
      tf.to_ = response.effective[i].child_frame_id;
      tf.name_ = QString::fromStdString(tf.from_ + " -> " + tf.to_);
      tf.imarker_ = false;
      tf.imported_ = true;
      tf.publishing_enabled_ = response.modified[i];
      tf.values_[0] = response.effective[i].transform.translation.x;
      tf.values_[1] = response.effective[i].transform.translation.y;
      tf.values_[2] = response.effective[i].transform.translation.z;
      tf2::Quaternion q;
      tf2::fromMsg(response.effective[i].transform.rotation, q);
      tf2::Matrix3x3(q).getRPY(tf.values_[3], tf.values_[4], tf.values_[5]);
      for (int j = 3; j < 6; ++j)
        tf.values_[j] *= 180.0 / M_PI;
      active_tf_list_.push_back(tf);
    }
    create_tab_->updateFromList();
    create_tab_->manipulate_tab_->updateTFList();
    QMessageBox::information(this, tr("Load complete"), QString::fromStdString(response.message));
  }

  void saveLoadTFTab::save()
  {
    QString filters("rviz tf files (*.tf);;All files (*.*)");
    QString default_filter("rviz tf files (*.tf)");

    std::string pkg_path = ament_index_cpp::get_package_share_directory("tf_visual_tools") + "/config";

    QString directory =
        QFileDialog::getSaveFileName(0, "Save TF File", QString::fromStdString(pkg_path), filters, &default_filter);

    if (directory.length() == 0)
      return;

    full_save_path_ = directory.toStdString();

    // check if user specified file extension
    std::size_t found = full_save_path_.find(".");
    if (found == std::string::npos)
      full_save_path_ += ".tf";

    if (!remote_receiver_->calibrationProxyAvailable())
    {
      std::ofstream out_file(full_save_path_);
      if (!out_file)
      {
        QMessageBox::warning(this, tr("Save failed"), tr("Unable to write the selected TF file."));
        return;
      }
      out_file << "# id from to imarker menus x y z roll pitch yaw\n";
      out_file << std::setprecision(17);
      for (const auto &tf : active_tf_list_)
      {
        out_file << tf.id_ << ' ' << tf.from_ << ' ' << tf.to_ << ' ' << tf.imarker_ << " 0";
        for (double value : tf.values_)
          out_file << ' ' << value;
        out_file << '\n';
      }
      QMessageBox::information(this, tr("Save complete"), tr("Saved the current TF adjustment list."));
      return;
    }

    RCLCPP_INFO(rclcpp::get_logger("save"), "file saved as = %s", full_save_path_.c_str());

    tf_visual_tools::srv::Snapshot::Response response;
    if (!remote_receiver_->snapshot("save", full_save_path_, response))
      QMessageBox::warning(this, tr("Save failed"), QString::fromStdString(response.message));
    else
      QMessageBox::information(this, tr("Save complete"), QString::fromStdString(response.message));
  }

  TFVisualTools::~TFVisualTools() = default;

  void TFVisualTools::shutdown()
  {
    TFRemoteReceiver::getInstance().shutdown();
  }
} // namespace tf_visual_tools

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(tf_visual_tools::TFVisualTools, rviz_common::Panel)
