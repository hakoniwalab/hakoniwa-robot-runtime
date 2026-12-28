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
           C library API (I/O handles)
                 |
       standard / external I/O adapters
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
用いて登録する。外部ライブラリはこれと独立した C ABI から独自のデータ型と
入出力の変換処理を登録できる。Runtime は型情報、ハンドル、転送と時間進行を管理し、
機体固有のデータ形式の解釈と物理量への変換は各 I/O アダプタが担当する。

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

物理バインディングから scalar actuator (position / velocity / effort)、
RobotState の標準センサおよび診断用のアクチュエータ・MultiDOF ボディ状態の
標準 I/O を構成する。アクチュエータを持たないセンサ構成や受動モデルも利用できる。
差動駆動の速度ベクトル、関節軌道などの複合指令は、外部 I/O アダプタを登録し、
必要な物理関節への指令へ変換する。既存の PDU 用コントローラ・サービスの
マニフェストは Endpoint モード用の契約である。
センサの利用可否は構成した物理・センサバックエンドによって決まる。
標準センサの型名は物理センサモデルの選択に用いる。
外部アダプタは登録した独自型のポートから、標準の計測や物理状態を読み、
独自の計測処理とデータ形式を提供できる。
RGB カメラと render 方式の depth カメラには画像レンダラーを備える構成が必要で、
現在のヘッドレスライブラリは ray 方式の距離・画像計測を提供する。
画像の標準データ型と読み取り処理も定義済みである。

## C API

公開ヘッダは `hakoniwa/robot_runtime/embedded/runtime.h` と
`hakoniwa/robot_runtime/embedded/types.h`、
拡張用の `hakoniwa/robot_runtime/embedded/io_extension.h`。
組み込み API の ABI は 2、
各標準レコードのデータ型 ID はバージョン付きで固定する。
アクチュエータ指令、アクチュエータ状態、センサ計測、ボディ状態を同一の I/O
ハンドルで扱う。初期化時に型登録と I/O 解決を行い、`bind_io` で期待する方向、
型 ID、固定長・可変長の種別とサイズを照合して型付きハンドルを取得する。
I/O 情報には方向、型 ID、固定長構造体のサイズまたは可変長ペイロードの最大サイズ、
標準スカラーアクチュエータ指令の場合は
指令型と上下限を含める。ハンドルは Runtime インスタンスに属し、
reset をまたいで利用できる。

| 標準データ型 | 対応する物理量 |
| --- | --- |
| ActuatorCommandV1 | position / velocity / effort の設定値 |
| ActuatorStateV1 | 関節位置・速度・トルク |
| BodyStateV1 | MultiDOF ボディ状態 |
| JointSensorV1 | 関節センサ計測 |
| TouchV1 | 押下状態（`pressed`）と接触力 [N]（`has_force` が 1 のときの `force_n`） |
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
| bind_io | 初期化時に型 ID、方向、レイアウト、サイズを検証済みの型付きハンドルを取得する |
| register_data_type / find_data_type / get_data_type_info | データ型の登録、名前・バージョンによる解決、型情報の取得 |
| register_io | Runtime インスタンスに外部 I/O アダプタを追加する |
| write / write_raw | 固定長・可変長型の入力を検証し、対応するアダプタへ渡す |
| step | モデルの固定刻みで指定回数だけ進め、完了後に状態を公開する |
| get_time | 最終完了時刻と物理ステップ幅を返す |
| read / read_raw | 固定長・可変長型の状態・計測データを呼び出し元のバッファへコピーする |
| read_typed / write_typed / read_raw_typed / write_raw_typed | 型付きハンドルによる固定長・可変長データの転送 |
| reset | 指定したステップ境界時刻に物理とセンサを戻し、保持指令を消去する |

read/write はハンドルの所属、I/O 方向、バージョン付き型 ID、固定長構造体の
正確なサイズを確認する。初期化時に契約を検証した型付きハンドルでは
`read_typed` / `write_typed` と可変長用の `read_raw_typed` / `write_raw_typed` を利用する。
実行時は登録済みハンドルを直接使い、型レジストリの検索や型 ID の再照合を省く。
ハンドルの所属、方向、各転送のバッファ容量とペイロード長は毎回検証する。
標準アクチュエータ指令は設定された指令型と有限値を検証する。
失敗時は TYPE_MISMATCH、SIZE_MISMATCH、DIRECTION_MISMATCH 等を返し、
読み出し先の値、保持入力、物理指令の変更を防ぐ。

画像と LiDAR の可変長配列は Runtime が所有する不変スナップショットへの
読み取り専用ビューとして返す。ビューの有効期間は次の step / reset / destroy
までとし、呼び出し元はメモリを解放する必要がない。

未指令時は既存 Plant のフォールバックを使う。指令は更新・リセットまで保持する。
センサが最初の計測を完了するまでは NOT_READY を返す。
API はエラーコードとスレッドローカルの診断メッセージを返す。同一ハンドルに
対する操作は呼び出し元が直列化する。
途中で物理演算が失敗した場合は reset により復帰するか、ハンドルを解放する。

## 独自型と I/O アダプタの登録

型定義とポート定義を独立させる。独自型は外部ライブラリの公開ヘッダで定義し、
`HakoRobotRuntimeDataTypeInfoV1` に型名、バージョン、固定長または可変長の種別、
サイズを設定して `hako_robot_runtime_register_data_type` で登録する。
型名は提供元の名前空間で修飾する。フィールドの順序・型・配置、バイト列の符号化、
物理単位や意味を変更する場合は、構造体のサイズが同じ場合も必ずバージョンを更新する。

型レジストリはプロセス全体で共有する。同じ型名・バージョン・種別・サイズの
再登録は同じ ID を返し、種別やサイズの競合を拒否する。
型の互換性検証は登録された種別とサイズに基づくため、フィールド構成や意味の
整合性は型の提供元がバージョン管理によって保証する。
標準型の固定 ID を維持し、独自型には上位の予約範囲から一意の ID を払い出す。
独自型 ID はプロセス内の値であり、永続化する場合は型名とバージョンを利用する。

Runtime の create 後に C の `HakoRobotRuntimeIoAdapterV1` を登録する。
種別、ポート名、登録済み型 ID、コンテキストとコールバックを指定する。
標準 I/O と同じ find_io / get_io_info / bind_io によって利用する型を初期化時に確定する。
実行中は型付きハンドルで固定長・可変長データを受け渡す。
ポートとアダプタの状態は Runtime インスタンスごとに管理し、
後からポートを追加しても取得済みハンドルは有効である。

| コールバック | 呼び出す時点と責務 |
| --- | --- |
| read | 最新の計測値を独自型のバイトビューとして返す。Runtime がサイズを検証してコピーする |
| write | 入力データを検証し、必要な標準物理アクチュエータ指令を sink に提出する |
| update（任意） | 受理時刻と Runtime が保持する入力のコピーを使い、各物理ステップの直前に指令を計算する |
| sample（任意） | 各物理ステップの完了後、標準計測や状態を使い独自の計測処理を実行する |
| reset / release（任意） | 外部コンテキストの初期化と解放を実行する |

write/update のコマンド sink には、同一 Runtime の標準スカラー指令ハンドルと
指令型・値を複数提出できる。全件の変換と検証が成功した場合に指令をまとめて反映する。
一件でも不正な対象・型・値、または同一対象への重複指令があれば、そのトランザクション
を拒否する。update は登録順に各ステップの直前で動作し、複数の update が発行する
指令も同じトランザクションに含める。同じ物理アクチュエータを継続制御する
有効な update アダプタは一つとする。複数の update が同じ対象へ指令を提出すると、
ステップはエラーとなり、Runtime の reset が必要になる。

update 用の入力は Runtime がコピーし、元の受理時刻とともに同じポートへの
次の成功した write または reset まで保持する。別のポートへの write では保持入力が
継続して有効になる。例えば軌道の update が有効な状態で Twist を別ポートに書くと、
次の物理ステップで軌道が物理指令を再設定する。
運転中のモード切り替えは単一の update アダプタの入力内で表現する。
独立した入力解除と指令所有権・優先順位は
[Issue #93](https://github.com/hakoniwalab/hakoniwa-robot-runtime/issues/93) で検討する。

保持中に参照するデータはペイロード内に収めるか、必要な寿命を持たせる。
固定長の保持入力は登録時にバッファを確保する。可変長の入力用バッファは再利用し、
必要な容量が増えた場合に拡張する。物理アクチュエータ指令の一時バッファも
Runtime の初期化時に物理アクチュエータ数分を確保し、各変換時に再利用する。
reset 時に保持入力を消去し、各アダプタの reset を呼び出す。
独自の状態を持つアダプタは、その状態の検証と更新の整合性も管理する。

read、write、update、sample コールバックは Runtime の最新状態を読み取れる。
コールバック内からの Runtime の変更操作や同一ポートへの再帰的な読み出しを拒否する。
コールバックは同期実行し、アダプタのコードとコンテキストは Runtime の破棄まで
有効にする。release コールバックを登録した場合は破棄時に Runtime が呼び出す。

固定長型は read_typed/write_typed、可変長型は登録した上限までのバイト列として
read_raw_typed/write_raw_typed で受け渡せる。
read_raw_typed の出力先を NULL、容量を 0 にすると
必要な長さを取得できる。容量不足時は BUFFER_TOO_SMALL と必要な長さを返し、
出力先のバッファを維持する。空の可変長ペイロードも扱える。
アダプタが独自のバイト列形式と検証を定義し、Runtime は共通の転送契約を提供する。
標準型の借用ビューは固定長レコードの一部として従来の寿命規則に従う。

例えば左右車輪の独自指令型を持つ外部ライブラリの変換処理は次のように記述できる。

```c
#include <string.h>
#include <hakoniwa/robot_runtime/embedded/io_extension.h>

typedef struct { double left; double right; } WheelPair;
typedef struct { const HakoRobotRuntimeIo *left, *right; } WheelBinding;

static int32_t write_pair(void *context, const HakoRobotRuntime *runtime,
    const void *data, size_t size, uint64_t time, HakoRobotRuntimeCommandSink *sink)
{
    WheelBinding *binding = context;
    WheelPair pair;
    (void)runtime;
    (void)time;
    if (size != sizeof(pair)) {
        return HAKO_ROBOT_RUNTIME_SIZE_MISMATCH;
    }
    memcpy(&pair, data, sizeof(pair));
    int32_t status = hako_robot_runtime_command_sink_set(
        sink, binding->left, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, pair.left);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_command_sink_set(
            sink, binding->right, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, pair.right);
    }
    return status;
}

int32_t register_pair(HakoRobotRuntime *robot, WheelBinding *binding,
    HakoRobotRuntimeDataType *type, const HakoRobotRuntimeIo **port)
{
    HakoRobotRuntimeDataTypeInfoV1 info = {
        "org.example.WheelPair", 1, HAKO_ROBOT_RUNTIME_DATA_FIXED, sizeof(WheelPair)
    };
    int32_t status = hako_robot_runtime_register_data_type(&info, sizeof(info), type);
    if (status != HAKO_ROBOT_RUNTIME_OK) {
        return status;
    }
    HakoRobotRuntimeIoAdapterV1 adapter = {0};
    adapter.name = "wheel_pair";
    adapter.kind = HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND;
    adapter.data_type = *type;
    adapter.context = binding;
    adapter.write = write_pair;
    return hako_robot_runtime_register_io(robot, &adapter, sizeof(adapter), port);
}
```

`WheelBinding` には初期化時に解決した左右車輪の標準指令ハンドルを設定する。
登録後は払い出された型 ID とポートを bind_io で期待する固定長型・方向と照合する。
以降は `WheelPair` と取得した型付きハンドルを write_typed に渡す。

独立した C の共有ライブラリによる固定長・可変長型の登録、Twist、時間軌道、
センサ履歴と受動モデルの試験を [外部プロバイダ](../tests/embedded_extension/provider.c)
と [回帰試験](../tests/embedded_extension/test_extension.c) に実装している。

### ビルドとリンク

必要なライブラリは MuJoCo SDK、MuJoCo Robots の物理ラッパーと
Sensor Adapter のヘッダである。MuJoCo Robots の JSON サブモジュールも取得する。
SDK のバージョンは [MUJOCO_VERSION.txt](../MUJOCO_VERSION.txt) を参照する。

[tools/hako.py](../tools/hako.py) がビルド、試験、インストールをまとめて行う。

```sh
export MUJOCO_ROOT=/path/to/mujoco-sdk   # ビジネスパックの Workspace の中では不要
python3 tools/hako.py doctor
python3 tools/hako.py build
python3 tools/hako.py test
python3 tools/hako.py install --install-dir /path/to/install
```

MuJoCo Robots と Sensor Adapter は、このリポジトリの隣から取る。別の場所のときは
`HAKONIWA_MUJOCO_ROBOTS_ROOT` と `HAKONIWA_SENSOR_ADAPTER_ROOT` に指定する。
CMake を直接使うときは次のとおり。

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
インストール済みライブラリを使い、外部プロバイダだけを別の CMake プロジェクトで
ビルドして試験することもできる。

```sh
cmake -S tests/embedded_extension -B build-external \
  -DCMAKE_PREFIX_PATH=/path/to/install -DCMAKE_BUILD_TYPE=Release
cmake --build build-external
ctest --test-dir build-external --output-on-failure
```

macOS/Linux では固定長の標準 I/O について、初期化済みの通常ハンドルと型付き
ハンドルの転送時間を比較できる。各経路を200万回ずつ7セット交互に計測する。
型登録・バインドと物理ステップは計測区間の外に置く。

```sh
cmake --build build-external --target hako-embedded-io-benchmark
build-external/hako-embedded-io-benchmark tests/fixtures/embedded/manifest.json
```

ライブラリには既存のセンサカタログを組み込んでいるため、インストール後の
センサ設定の検証も同じバージョンのカタログで実行できる。
センサを利用する場合は、ライブラリ構成側の C++ コードが create の前に対応する
センサ実装記述子を
`hakoniwa::robot_runtime::embedded::register_sensor_implementation` で登録する。
登録用ヘッダは `hakoniwa/robot_runtime/embedded/sensor_implementation.hpp` とする。

例えば速度アクチュエータのあるモデルを構成済みとすると、初期化と1ステップの処理は
次のようになる。

```c
#include <stddef.h>
#include <hakoniwa/robot_runtime/embedded/runtime.h>

HakoRobotRuntime *robot = NULL;
/* Register the application's sensor implementation first. */
if (hako_robot_runtime_create("asset-manifest.json", &robot)
        == HAKO_ROBOT_RUNTIME_OK) {
    const HakoRobotRuntimeIo *wheel = NULL, *sensor = NULL;
    const HakoRobotRuntimeTypedIo *wheel_io = NULL, *sensor_io = NULL;
    int status = hako_robot_runtime_find_io(
        robot, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, "left_wheel", &wheel);
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_find_io(
            robot, HAKO_ROBOT_RUNTIME_IO_SENSOR, "rf", &sensor);
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_bind_io(robot, wheel, HAKO_ROBOT_RUNTIME_IO_WRITE,
            HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
            sizeof(HakoRobotRuntimeActuatorCommandV1), &wheel_io);
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_bind_io(robot, sensor, HAKO_ROBOT_RUNTIME_IO_READ,
            HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
            sizeof(HakoRobotRuntimeRangeV1), &sensor_io);
    }
    /* Reuse the validated typed handles at each device tick. */
    HakoRobotRuntimeActuatorCommandV1 command = {HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 3.0};
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_write_typed(robot, wheel_io, &command, sizeof(command));
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        status = hako_robot_runtime_step(robot, 1);
    }
    if (status == HAKO_ROBOT_RUNTIME_OK) {
        HakoRobotRuntimeRangeV1 reading;
        status = hako_robot_runtime_read_typed(robot, sensor_io, &reading, sizeof(reading));
        /* NOT_READY means the sensor has not sampled yet. */
    }
    hako_robot_runtime_destroy(robot);
}
```

## C++ での構成

Runtime のソースと同じ機能定義で構成側のコードをビルドする。
`runtime_parts.hpp` の `embedded::create` に `RuntimeParts` を渡すと、
入力元、制御器、状態の配信先を登録順に追加できる。制御器と配信先は標準の処理に続いて動作する。
画像描画器の生成関数を指定すると、最初に必要になった時点で一度だけ呼び出し、
同じ Runtime のセンサで描画器を共有する。空の構成は C API の create と同じ動作になる。
独自の C 入口を定義する場合は `HAKO_RUNTIME_EMBEDDED_CREATE_SOURCE` をビルド対象から外す。

関節やボディの状態を Endpoint 経由で配信する場合は、[状態配信の設定](state-publishers.md) に従って
`load_state_publishers` が返す配信先を `RuntimeParts::publishers` に追加する。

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
を使う。Python から C API を呼び、車輪角速度、測距と光センサの計測値を関数で
受け渡す。OpenEL の C 共有ライブラリが左右車輪の指令と光センサの固定長型、
モータ指令配列と測距フレームの可変長型を定義・登録する。
既存の迷路ナビゲータの回帰試験ではボディのシミュレーション状態を
位置フィードバックとして利用する。Athrill 上のゲストでの最終的な走行制御は
実機のデバイスインターフェースに基づいて行う。

検証項目は、時刻の進行、指令保持・リセット、独立した複数インスタンス、
型・サイズ・方向・ハンドル所属の検証、標準センサ型の変換、距離と機体移動の整合性、
外部型登録、固定長と可変長の転送、センサだけの構成、Classic 迷路の完走とする。
