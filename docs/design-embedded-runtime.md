# 組み込み Robot Runtime

## 目的

Athrill のホストプロセス内から Robot Runtime のアクチュエータ、物理演算、
センサを同期的な関数呼び出しで利用する。CPU エミュレータ以外の C/C++ や
Python (FFI) のアプリケーションでも同じインターフェースを利用できる。

```
Athrill (host process)
  Guest Linux / ROS 2 / device driver
                 |
  virtual GPIO / PWM / SPI / I2C device
                 |
           C library API
                 |
  ActuatorRuntime -> MuJoCo Plant -> SensorStage
```

仮想デバイスはゲストのレジスタ・バスの動作、電気的な入出力を再現する。
Robot Runtime は関節の物理量とセンサの計測値を提供する。
例えば Raspberry Pi Mouse の PWM 周波数から車輪角速度への変換、
距離から光センサの ADC 値への変換、パルスカウンタは機体固有の
仮想デバイス側が担当する。

## Runtime の構成

組み込み用の共有ライブラリを既存の Runtime ソースグループから構築する。
入力は関数呼び出しでセットされたアクチュエータ目標値を保持する Controller、
出力は物理ステップ完了時の RobotState を保持する Publisher で構成する。
ActuatorRuntime、Arbiter、MuJoCo Plant、SensorStage と物理バインディングの
設定検証を共用する。MuJoCo Plant が既存のコマンド型、リミット、フォールバック
を適用する。

同一プロセス内で値を受け渡すため、組み込みライブラリは Endpoint、
PDU Registry の生成コード、Hakoniwa Asset、Conductor、Runner を必要としない。
ライブラリの実行主体は呼び出し元であり、内部で制御ループを起動しない。
センサ実装ライブラリは組み込みライブラリの構成時に、従来の C++ 実装記述子を
用いて登録する。制御側の C API は構成済みライブラリの I/O と実行に集約する。

## 設定

既存の asset manifest と同じ物理モデル、アクチュエータの spec / mjcf_binding、
sensor_instances、MultiDOF のボディバインディングを利用する。組み込み API
からのロードでは PDU 用の pdu_def、endpoint、pdu_robot、pdu_config は省略できる。
組み込み向けのマニフェスト形式は
[`embedded-asset-manifest.schema.json`](../schemas/runtime/embedded-asset-manifest.schema.json)
で管理する。joint_state と sensor_output の配信設定は既存マニフェストとの
互換性のため受け付け、組み込み時の状態取得は共通の読み取り API に集約する。
センサ計測の周期、シード、ワールド座標は既存のセンサ設定に従う。
各ファイルの相対パスは既存のマニフェスト解決規則に従う。

実装は scalar actuator (position / velocity / effort)、RobotState の標準センサ
および診断用のアクチュエータ・MultiDOF ボディ状態を I/O として公開する。
PDU を使うコントローラやサービスは設定エラーとして返す。
センサの利用可否は構成した物理・センサバックエンドによって決まる。
RGB カメラと render 方式の depth カメラには画像レンダラーを備える構成が必要で、
現在のヘッドレスライブラリは ray 方式の距離・画像計測を提供する。
画像の標準データ型と読み取り処理も定義済みである。

## C API

公開ヘッダは `hakoniwa/robot_runtime/embedded/runtime.h` と
`hakoniwa/robot_runtime/embedded/types.h`。組み込み API の ABI は 2、
各標準レコードのデータ型 ID はバージョン付きで固定する。
アクチュエータ指令、アクチュエータ状態、センサ計測、ボディ状態を同一の I/O
ハンドルで扱う。初期化時に設定上の名前と I/O 種別でハンドルを取得する。
I/O 情報には方向、型 ID、公開構造体のサイズ、アクチュエータ指令の場合は
指令型と上下限を含める。ハンドルは Runtime インスタンスに属し、
reset をまたいで利用できる。

| 標準データ型 | 対応する物理量 |
| --- | --- |
| ActuatorCommandV1 | position / velocity / effort の設定値 |
| ActuatorStateV1 | 関節位置・速度・トルク |
| BodyStateV1 | MultiDOF ボディ状態 |
| JointSensorV1 | 関節センサ計測 |
| RangeV1 | 距離・計測範囲・分散 |
| ImuV1 | 角速度・加速度 |
| ForceTorqueV1 | 力・トルク |
| MagneticFieldV1 / PressureV1 | 磁場・気圧 |
| GpsV1 | 緯度経度高度・速度・精度 |
| LidarV1 | 走査情報・距離配列・点群 |
| DepthImageV1 / RgbImagesV1 | 深度画像・RGB 画像とカメラ情報 |

公開構造体の項目は既存 RobotState の意味と物理単位を反映する。
内部の C++ データを標準 C 構造体へ変換する処理は Runtime が担当する。
時刻は整数のマイクロ秒とする。

| 操作 | 契約 |
| --- | --- |
| create / destroy | 設定、物理モデル、Runtime、センサを所有し、解放する |
| get_io_count / get_io_at / find_io | 入出力を列挙、または名前と種別から解決する |
| get_io_info | ハンドルに結び付いた型 ID、方向、レコードサイズ等を取得する |
| write | 指定した型の有効な指令を保持し、次の物理ステップから適用する |
| step | モデルの固定刻みで指定回数だけ進め、完了後に状態を公開する |
| get_time | 最終完了時刻と物理ステップ幅を返す |
| read | 指定型の状態・計測レコードを呼び出し元のバッファへコピーする |
| reset | 指定したステップ境界時刻に物理とセンサを戻し、保持指令を消去する |

read/write はハンドルの所属、I/O 方向、バージョン付き型 ID、公開構造体の
正確なサイズを確認する。アクチュエータ指令は設定された指令型と有限値を検証する。
失敗時は TYPE_MISMATCH、SIZE_MISMATCH、DIRECTION_MISMATCH 等を返し、
読み出し先の値や保持している指令は更新しない。

画像と LiDAR の可変長配列は Runtime が所有する不変スナップショットへの
読み取り専用ビューとして返す。ビューの有効期間は次の step / reset / destroy
までとし、呼び出し元はメモリを解放する必要がない。
新しい計測型をサポートする場合は、Runtime のデータモデル、バージョン付き型 ID、
C 構造体および I/O カタログの変換処理を拡張する。
ハンドルの取得と read/write の契約はそのまま利用できる。

未指令時は既存 Plant のフォールバックを使う。指令は更新・リセットまで保持する。
センサが最初の計測を完了するまでは NOT_READY を返す。
API はエラーコードとスレッドローカルの診断メッセージを返す。同一ハンドルに
対する操作は呼び出し元が直列化する。
途中で物理演算が失敗した場合は reset により復帰するか、ハンドルを解放する。

### ビルドとリンク

必要なライブラリは MuJoCo SDK、MuJoCo Robots の物理ラッパーと
Sensor Adapter のヘッダである。MuJoCo Robots の JSON サブモジュールも取得する。
SDK のバージョンは [MUJOCO_VERSION.txt](../MUJOCO_VERSION.txt) を参照する。

```sh
cmake -S . -B build-embedded \
  -DHAKONIWA_MUJOCO_ROBOTS_ROOT=../hakoniwa-mujoco-robots \
  -DHAKONIWA_SENSOR_ADAPTER_ROOT=../hakoniwa-sensor-adapter \
  -DMUJOCO_ROOT=/path/to/mujoco-sdk \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build-embedded
ctest --test-dir build-embedded --output-on-failure
cmake --install build-embedded --prefix /path/to/install
```

利用側の CMake ではインストール先を指定して
`find_package(hakoniwa_robot_runtime CONFIG REQUIRED)` を使い、
`hakoniwa::robot_runtime` にリンクする。
ライブラリには既存のセンサカタログを組み込んでいるため、インストール後の
センサ設定の検証も同じバージョンのカタログで実行できる。
センサを利用する場合は、ライブラリ構成側の C++ コードが create の前に対応する
センサ実装記述子を
`hakoniwa::robot_runtime::embedded::register_sensor_implementation` で登録する。
登録用ヘッダは `hakoniwa/robot_runtime/embedded/sensor_implementation.hpp` とする。

例えば速度アクチュエータのあるモデルを構成済みとすると、1ステップの処理は
次のようになる。

```c
#include <stddef.h>
#include <hakoniwa/robot_runtime/embedded/runtime.h>

HakoRobotRuntime *robot = NULL;
/* Register the application's sensor implementation first. */
if (hako_robot_runtime_create("asset-manifest.json", &robot)
        == HAKO_ROBOT_RUNTIME_OK) {
    const HakoRobotRuntimeIo *wheel = NULL, *sensor = NULL;
    int status = hako_robot_runtime_find_io(
        robot, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, "left_wheel", &wheel);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_find_io(
            robot, HAKO_ROBOT_RUNTIME_IO_SENSOR, "rf", &sensor);
    }
    HakoRobotRuntimeActuatorCommandV1 command = {HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 3.0};
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_write(robot, wheel,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, &command, sizeof(command));
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_step(robot, 1);
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        HakoRobotRuntimeRangeV1 reading;
        status = hako_robot_runtime_read(robot, sensor,
            HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, &reading, sizeof(reading));
        /* NOT_READY means the sensor has not sampled yet. */
    }
    hako_robot_runtime_destroy(robot);
}
```

## 時間同期

物理ステップの時間と計測時刻は既存の Plant を正本とする。Athrill の device
tick はこの固定刻みに合わせて API を呼び出す。MMIO の書き込みや読み取りは、
指令の保持や最新計測値の取得として処理する。物理時刻を進める責務は step
に集約する。

例えば物理刻みが 1 ms の場合、時刻 t までのゲストのデバイス出力を反映し、
1 ステップを実行する。t+1 ms の計測を次の区間で利用する。ホストの実時間
との同期が必要な場合は呼び出し元でペーシングする。

## Raspberry Pi Mouse 試作

OpenEL の既存 URDF 変換、Classic 迷路、MuJoCo モデルと 4 個の rangefinder
を使う。Python から C API を呼び、左右の車輪角速度と距離計測のみを関数で
受け渡す。既存の迷路ナビゲータの回帰試験ではボディのシミュレーション状態を
位置フィードバックとして利用する。Athrill 上のゲストでの最終的な走行制御は
実機のデバイスインターフェースに基づいて行う。

検証項目は、時刻の進行、指令保持・リセット、独立した複数インスタンス、
型・サイズ・方向・ハンドル所属の検証、標準センサ型の変換、距離と機体移動の整合性、
Classic 迷路の完走とする。
