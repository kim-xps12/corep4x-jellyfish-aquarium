# 出典と変更点

- 出典: https://github.com/m5stack/M5CoreP4X-UserDemo （commit 2bd4c4435ccb2d9deebe5783bf3b4fb3aed80923）の
  `components/m5_corep4_component/third_party_component/esp_lcd_st7102`
- 元: espressif/esp-iot-solution `components/display/lcd/esp_lcd_st7102`（Apache License 2.0、`license.txt`）
- M5Stack による変更: `include/esp_lcd_st7102.h` に CoreP4X の 480×480 パネル用の初期化コマンド列 `st7102_init_cmds` を追加
- このリポジトリでの変更: `CMakeLists.txt` から espressif/cmake_utilities への依存を削除。`idf_component.yml` は複製していない
