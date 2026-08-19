#include "kernel_cfg.h"
#include "app.h"
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <serial/newlib.h>

#include <spike/pup/motor.h>
#include <spike/pup/forcesensor.h>
#include <spike/pup/ultrasonicsensor.h>
#include <spike/hub/display.h>

/*
 * 超音波センサの視野(FOV)調査プログラム。
 *
 * 正面に物体を固定で置いた状態で実行すると、その場旋回しながら
 * 「モータのエンコーダ角度(motor_deg), 距離(distance_mm), 物体を検出しているか(presence)」
 * をUSBシリアルにCSV出力する。あとでmotor_degとpresenceの関係を見れば、
 * どの角度範囲で物体を検出できていたか(=視野の広さ)が分かる。
 *
 * IMUは使わない(キャリブレーション待ちでハングする問題を避けるため)。
 * 角度の基準にはモータのエンコーダ値を使う(ドリフトせず正確。ただし
 * ロボット本体の回転角度そのものではなく、車輪ギア比に応じた相対値である点に注意)。
 */

/* ポート定義(実機の接続に合わせて変更すること) */
static const pbio_port_id_t left_motor_port        = PBIO_PORT_ID_B;
static const pbio_port_id_t right_motor_port       = PBIO_PORT_ID_A;
static const pbio_port_id_t force_sensor_port      = PBIO_PORT_ID_D;
static const pbio_port_id_t ultrasonic_sensor_port = PBIO_PORT_ID_F;

/* その場旋回のパワー(左右逆符号で回転する)。視野境界を細かく見たいのでゆっくりめ */
#define SPIN_POWER          (25)

/* 旋回を続ける時間[msec](安全のための上限。エンコーダに関係なくここで必ず止まる) */
#define SCAN_DURATION_MS    (8000)

/* サンプリング周期[msec] */
#define SAMPLE_INTERVAL_MS  (30)

/* USBシリアルへのCSV出力は毎サンプルではなく、この回数に1回だけ行う(負荷軽減用の間引き) */
#define SERIAL_LOG_DIVIDER  (2)

/* メインタスク(起動時にのみ関数コールされる) */
void main_task(intptr_t unused) {
  /* 明示的にUSBシリアルへの出力ストリームを開く */
  FILE *fp = serial_open_newlib_file(SIO_USB_PORTID);

  fprintf(fp, "+-------------------------------------------+\n");
  fprintf(fp, "|   Ultrasonic Sensor Field-of-View Survey   |\n");
  fprintf(fp, "+-------------------------------------------+\n");
  fprintf(fp, "Place a fixed object in front of the sensor before starting.\n");

  /* デバイスの取得 */
  pup_motor_t  *left_motor        = pup_motor_get_device(left_motor_port);
  pup_motor_t  *right_motor       = pup_motor_get_device(right_motor_port);
  pup_device_t *force_sensor      = pup_force_sensor_get_device(force_sensor_port);
  pup_device_t *ultrasonic_sensor = pup_ultrasonic_sensor_get_device(ultrasonic_sensor_port);

  /* モータの初期化(2輪とも正のパワーで前進する向きに揃え、エンコーダを0にリセット) */
  pup_motor_setup(left_motor,  PUP_DIRECTION_COUNTERCLOCKWISE, true);
  pup_motor_setup(right_motor, PUP_DIRECTION_CLOCKWISE,        true);

  hub_display_off();

  /* フォースセンサーが押下されるまで待機 */
  fprintf(fp, "Press force sensor to start scanning...\n");
  while (!pup_force_sensor_touched(force_sensor)) {
    dly_tsk(10 * 1000);
  }

  /* 念のためエンコーダを0にリセットしてから開始 */
  pup_motor_reset_count(left_motor);

  fprintf(fp, "SCAN_START\n");
  fprintf(fp, "motor_deg,distance_mm,presence\n");

  /* その場で旋回開始(左右のモータに逆向きのパワーを与える) */
  pup_motor_set_power(left_motor,  SPIN_POWER);
  pup_motor_set_power(right_motor, -SPIN_POWER);

  /* SCAN_DURATION_MS経過するまで、モータ角度・距離・検出有無を記録し続ける */
  uint32_t elapsed_ms = 0;
  uint32_t sample_count = 0;
  while (elapsed_ms < SCAN_DURATION_MS) {
    int32_t motor_deg = pup_motor_get_count(left_motor);
    int32_t distance   = pup_ultrasonic_sensor_distance(ultrasonic_sensor);
    bool    presence   = pup_ultrasonic_sensor_presence(ultrasonic_sensor);

    /* CSV形式(モータ角度, 距離mm, 検出有無)でUSBシリアルに出力(PCでの後解析用)。負荷軽減のため間引く */
    if ((sample_count % SERIAL_LOG_DIVIDER) == 0) {
      fprintf(fp, "%ld,%ld,%d\n", (long)motor_deg, (long)distance, presence ? 1 : 0);
    }
    sample_count++;

    /* 視野に入っている(検出中)かどうかをハブディスプレイでリアルタイムに可視化する
       (全点灯=検出中、消灯=視野外) */
    if (presence) {
      static uint8_t full_on[5][5];
      for (int row = 0; row < 5; row++) {
        for (int col = 0; col < 5; col++) {
          full_on[row][col] = 100;
        }
      }
      hub_display_image((uint8_t*)full_on);
    } else {
      hub_display_off();
    }

    dly_tsk(SAMPLE_INTERVAL_MS * 1000);
    elapsed_ms += SAMPLE_INTERVAL_MS;
  }

  /* モータを停止 */
  pup_motor_stop(left_motor);
  pup_motor_stop(right_motor);

  fprintf(fp, "SCAN_END\n");
  fprintf(fp, "Scan complete. Check motor_deg range where presence=1 to find the FOV width.\n");

  hub_display_off();

  /* タスク終了(この行には到達しない) */
  ext_tsk();
}
