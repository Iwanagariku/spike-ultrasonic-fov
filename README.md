# spike-ultrasonic-fov

LEGO SPIKE Prime / MINDSTORMS 対応の [spike-rt (RasPike-ART)](https://github.com/ETrobocon/spike-rt-RasPike-ART) SDK 上で動作する、超音波センサの**視野(Field of View)を調べる**ためのプログラムです。

正面に物体を固定で置いた状態でその場旋回させ、「どの角度範囲でその物体を検出できるか」を記録することで、超音波センサの検出コーン(視野角)の広さを実測できます。

TOPPERS/ASPカーネル上で動くCアプリケーションとして実装しています。

## 特徴

- **IMUを使いません**。IMUの静止キャリブレーション待ちでハングする問題を避けるため、角度の基準には**モータのエンコーダ値**(`pup_motor_get_count`)を使っています。ドリフトせず正確ですが、ロボット本体の実際の回転角度そのものではなく、車輪のギア比に応じた相対値である点に注意してください。
- フォースセンサー押下でスキャン開始
- 左右モータへ逆向きパワーを与えてその場旋回(視野境界を細かく見られるようゆっくりめの設定)
- 30ms間隔で「モータ角度・距離・検出有無(presence)」を計測し、`motor_deg,distance_mm,presence` のCSV形式でUSBシリアルに出力
- ハブディスプレイをリアルタイムインジケーターとして使用：**物体を検出中は全点灯、視野外では消灯**。目視でも視野の境界がだいたい分かる
- 最大8秒(`SCAN_DURATION_MS`)で自動停止

## ファイル構成

| ファイル | 内容 |
|---|---|
| `app.c` | メインタスク。旋回・センシング・シリアル出力・ハブ表示のロジック |
| `app.h` | タスク優先度・スタックサイズの定義 |
| `app.cfg` | カーネルへのタスク登録(コンフィギュレータ用) |
| `Makefile.inc` | このアプリ用のビルド設定 |

## 使い方

1. [spike-rt (RasPike-ART)](https://github.com/ETrobocon/spike-rt-RasPike-ART) をクローンし、`sdk/workspace/` 以下にこのリポジトリの内容を `sample_ultrasonic_fov` などの名前で配置

```bash
cp -r /path/to/spike-ultrasonic-fov sdk/workspace/sample_ultrasonic_fov

cd sdk/workspace
make img=sample_ultrasonic_fov
make upload   # 実機がDFUモードで接続されている状態で書き込み
```

2. 超音波センサの正面、適当な距離(例:20cm)に物体(壁や箱など)を固定で置く
3. フォースセンサーを押してスキャン開始
4. USBシリアルのログを記録し、`presence` が `1` になっている `motor_deg` の範囲を確認する → その範囲の角度幅が視野角のおおよその目安になる

## ポート設定

`app.c` 内の以下の定義を、実機の接続に合わせて変更してください。

```c
static const pbio_port_id_t left_motor_port        = PBIO_PORT_ID_B;
static const pbio_port_id_t right_motor_port       = PBIO_PORT_ID_A;
static const pbio_port_id_t force_sensor_port      = PBIO_PORT_ID_D;
static const pbio_port_id_t ultrasonic_sensor_port = PBIO_PORT_ID_F;
```

## 調整可能なパラメータ

| 定数 | 内容 |
|---|---|
| `SPIN_POWER` | その場旋回のモータパワー(-100〜100)。視野境界を細かく見たいので低め推奨 |
| `SCAN_DURATION_MS` | 旋回を続ける最大時間[msec](安全のための上限) |
| `SAMPLE_INTERVAL_MS` | センサのサンプリング周期[msec] |
| `SERIAL_LOG_DIVIDER` | USBシリアルへのCSV出力を何サンプルに1回行うか(負荷軽減用の間引き) |

## ライセンス

MIT
