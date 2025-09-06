#include "barc/log.hpp"
#include "main.h"

std::vector<lvgl_button> button_map;
lv_obj_t *stats_label;

void refresh_all_buttons() {
  for (int i = 0; i < button_map.size(); i++) {
    lv_style_set_border_color(button_map.at(i).style, lv_color_white());
    lv_style_set_text_color(button_map.at(i).style, lv_color_white());
  }

  if (color == RED) {
    lv_style_set_border_color(button_map.at(0).style, lv_color_hex(0xFF3131));
    lv_style_set_text_color(button_map.at(0).style, lv_color_hex(0xFF3131));
  } else if (color == BLUE) {
    lv_style_set_border_color(button_map.at(1).style, lv_color_hex(0x00D2FF));
    lv_style_set_text_color(button_map.at(1).style, lv_color_hex(0x00D2FF));
  }

  if (side == LEFT) {
    lv_style_set_border_color(button_map.at(2).style, lv_color_hex(0x39FF14));
    lv_style_set_text_color(button_map.at(2).style, lv_color_hex(0x39FF14));
  } else if (side == RIGHT) {
    lv_style_set_border_color(button_map.at(3).style, lv_color_hex(0x39FF14));
    lv_style_set_text_color(button_map.at(3).style, lv_color_hex(0x39FF14));
  }

  if (autonType == NINE_LONG) {
    lv_style_set_border_color(button_map.at(4).style, lv_color_hex(0x39FF14));
    lv_style_set_text_color(button_map.at(4).style, lv_color_hex(0x39FF14));
  } else if (autonType == FOUR_PLUS_THREE) {
    lv_style_set_border_color(button_map.at(5).style, lv_color_hex(0x39FF14));
    lv_style_set_text_color(button_map.at(5).style, lv_color_hex(0x39FF14));
  } else if (autonType == SOLO_AWP) {
    lv_style_set_border_color(button_map.at(6).style, lv_color_hex(0x39FF14));
    lv_style_set_text_color(button_map.at(6).style, lv_color_hex(0x39FF14));
  } else if (autonType == SKILLS) {
    lv_style_set_border_color(button_map.at(7).style, lv_color_hex(0x39FF14));
    lv_style_set_text_color(button_map.at(7).style, lv_color_hex(0x39FF14));
  }

  for (int i = 0; i < button_map.size(); i++) {
    if (!lv_obj_has_flag(button_map.at(i).button, LV_OBJ_FLAG_HIDDEN)) {
      lv_obj_add_flag(button_map.at(i).button, LV_OBJ_FLAG_HIDDEN);
      lv_obj_clear_flag(button_map.at(i).button, LV_OBJ_FLAG_HIDDEN);
    }
  }
}

static void event_handler(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *obj = lv_event_get_target(e);

  if (code == LV_EVENT_CLICKED) {
    int index = lv_obj_get_index(obj);

    switch (index) {
    case 0:
      // printf("Red\n");
      color = RED;
      break;
    case 1:
      // printf("Blue\n");
      color = BLUE;
      break;
    case 2:
      // printf("Left\n");
      side = LEFT;
      break;
    case 3:
      // printf("Right\n");
      side = RIGHT;
      break;
    case 4:
      // printf("Nine Long\n");
      autonType = NINE_LONG;
      break;
    case 5:
      // printf("Four plus Three\n");
      autonType = FOUR_PLUS_THREE;
      break;
    case 6:
      // printf("Solo AWP\n");
      autonType = SOLO_AWP;
      break;
    case 7:
      // printf("Skills\n");
      autonType = SKILLS;
      break;
    }

    refresh_all_buttons();
  }
}

void create_button(std::string button_text, int width, int height, int x, int y) {
  lv_style_t *style = new lv_style_t();
  lv_style_init(style);
  lv_style_set_bg_color(style, lv_color_black());
  lv_style_set_border_width(style, 2);
  lv_style_set_border_color(style, lv_color_white());

  lv_obj_t *btn = lv_btn_create(lv_scr_act());
  lv_obj_add_event_cb(btn, event_handler, LV_EVENT_ALL, NULL);
  lv_obj_align(btn, LV_ALIGN_TOP_LEFT, x, y);
  lv_obj_set_size(btn, width, height);
  lv_obj_add_style(btn, style, 0);

  lv_obj_t *label = lv_label_create(btn);
  lv_label_set_text(label, button_text.c_str());
  lv_obj_center(label);

  lvgl_button button = {btn, label, style};
  button_map.push_back(button);
}

bool print_to_controller = true;
int refresh_screen_loop() {
  char text[100];

  while (true) {
    barc::Pose odomPos = chassis.getOdometry().getPose();

    if (print_to_controller) {
      controller.print(2, 0, "%.1lf,%.1lf,%.1lf  ", odomPos.x, odomPos.y, odomPos.theta);
    }

    if (print_to_controller || currentLevel > INFO) {
      sprintf(text, "(%.2lf, %.2lf, %.2lf)     ", odomPos.x, odomPos.y, odomPos.theta);
      lv_label_set_text(stats_label, text);
    }

    pros::delay(300);
  }

  return 0;
}

void lvgl_screen_init() {
  // leaking memory rn
  create_button("Red", 120, 40, 5, 5);
  create_button("Blue", 120, 40, 135, 5);

  create_button("Left", 120, 40, 5, 50);
  create_button("Right", 120, 40, 135, 50);

  create_button("9 Long", 75, 40, 5, 95);
  create_button("4 + 3", 75, 40, 90, 95);
  create_button("SAWP", 75, 40, 175, 95);

  create_button("Skills", 250, 40, 5, 140);

  stats_label = lv_label_create(lv_scr_act());
  lv_label_set_text(stats_label, "Position is loading...");
  lv_obj_center(stats_label);
  lv_obj_align(stats_label, LV_ALIGN_TOP_LEFT, 300, 5);

  refresh_all_buttons();

  pros::Task screen_task(refresh_screen_loop);
}