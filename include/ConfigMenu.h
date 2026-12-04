#pragma once
#include <Arduino.h>

void ConfigMenu_begin();
bool ConfigMenu_isOpen();
void ConfigMenu_open();
void ConfigMenu_move(int direction);  // -1:上 / +1:下
void ConfigMenu_select();             // 確定・編集開始
void ConfigMenu_back();               // 編集取消 / メニュー終了
void ConfigMenu_draw();
