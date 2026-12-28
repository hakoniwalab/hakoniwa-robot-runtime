# 自分のロボットのイベントを、Runtime を変えずに足す

ボタンを押すと、走っている台車の荷台に箱が落ちるロボットを作ります。もう一度押すと、箱は消えます。
Robot Runtime のソースは 1 行も変えません。
自分のクラスを書いて Runtime に渡し、自分の共有ライブラリにします。
ライブラリは標準と同じ C API を持つので、呼ぶ側はライブラリを替えるだけです。

この方法は、[組み込み Robot Runtime](design-embedded-runtime.md) を使うロボットが対象です。
Hakoniwa のアセットとして動かし、入力がサービスでよい場合は、[プラグイン](howto-add-async-service.md)を使ってください。

| 書くもの | 役割 | 元になるクラス |
|---|---|---|
| `ButtonInput` | 1 回分の入力 | `IControllerInput` |
| `ButtonSource` | 外から来た入力を、1 ステップに 1 回渡す | `ICommandSource` |
| `BoxController` | 台車の状態を見て、箱をどこへ置くか決める | `IController` |
| `create.cpp` | 上のクラスを作って Runtime に渡す | なし |

## 0. 準備する

Bash を使い、最後まで同じシェルで実行します。
CMake 3.21 以降と、C++20 のコンパイラを用意します。
`MUJOCO_ROOT` は、`MUJOCO_VERSION.txt` と同じ版の MuJoCo を展開したルートです。
MuJoCo Robots は、submodule の `thirdparty/nolman` も取り出しておきます。
下のパスを手元に合わせて書き換えます。`WORK` には新しい作業ディレクトリを指定します。

```bash
B=/path/to/checkouts
RUNTIME="$B/hakoniwa-robot-runtime"
MUJOCO_ROBOTS="$B/hakoniwa-mujoco-robots"
SENSOR_ADAPTER="$B/hakoniwa-sensor-adapter"
MUJOCO_ROOT=/path/to/extracted/mujoco
WORK="$B/my-box-robot"
mkdir -p "$WORK"
cd "$WORK"
```

使うのは、`include/hakoniwa/robot_runtime/` の公開ヘッダだけです。

## 1. ロボットの設定を書く

箱には自由関節を付けます。
`box.json` で、この箱を「外から動かしてよい物」（mirror）にします。ここに書かない物は、Controller から動かせません。
`body/cart` と `body/box` の状態を、外から読めるようにします。

```bash
cat > world.xml <<'XML'
<mujoco model="box_robot">
  <option timestep="0.001" integrator="implicitfast"/>
  <worldbody>
    <geom name="floor" type="plane" size="20 20 0.1"/>
    <body name="cart" pos="0 0 0.05">
      <freejoint name="cart_free"/>
      <geom name="tray" type="box" size="0.2 0.15 0.01" pos="0 0 0.06" mass="2"/>
      <body name="rear" pos="-0.15 0 0">
        <joint name="rear" type="hinge" axis="0 1 0" damping="0.01"/>
        <geom type="sphere" size="0.05" pos="0 0.12 0" mass="0.2"/>
        <geom type="sphere" size="0.05" pos="0 -0.12 0" mass="0.2"/>
      </body>
      <body name="front" pos="0.15 0 0">
        <joint name="front" type="hinge" axis="0 1 0" damping="0.01"/>
        <geom type="sphere" size="0.05" pos="0 0.12 0" mass="0.2"/>
        <geom type="sphere" size="0.05" pos="0 -0.12 0" mass="0.2"/>
      </body>
    </body>
    <body name="box" pos="0 2 0.03">
      <freejoint name="box_free"/>
      <geom name="box" type="box" size="0.03 0.03 0.03" mass="0.05"/>
    </body>
  </worldbody>
  <actuator>
    <velocity name="drive" joint="rear" kv="0.1"/>
  </actuator>
</mujoco>
XML
cat > drive.json <<'JSON'
{
  "spec": {"joint_name": "rear", "type": "velocity", "limit": {"velocity": 10.0}},
  "mjcf_binding": {"actuator_name": "drive"}
}
JSON
cat > bodies.json <<'JSON'
{
  "spec": {"frame_id": "world", "bodies": [{"name": "cart"}, {"name": "box"}]},
  "mjcf_binding": {"bodies": [
    {"name": "cart", "mjcf_freejoint": "cart_free"},
    {"name": "box", "mjcf_freejoint": "box_free"}
  ]}
}
JSON
cat > box.json <<'JSON'
{
  "$schema": "https://hakoniwa.dev/schemas/mirror-body-controller.schema.json",
  "schema_version": 1,
  "spec": {"mirror_id": "box"},
  "mjcf_binding": {
    "freejoint": "box_free",
    "contact_bodies": [{"body_id": "box", "mjcf_freejoint": "box_free"}]
  }
}
JSON
echo '{}' > runtime.json
cat > manifest.json <<'JSON'
{
  "schema_version": 1,
  "name": "BoxRobot",
  "model": "world.xml",
  "runtime_config": "runtime.json",
  "components": [
    {"id": "drive", "kind": "actuator", "type": "joint_velocity_actuator", "config": "drive.json"},
    {"id": "box", "kind": "controller", "type": "mirror_body", "config": "box.json"},
    {"id": "body", "kind": "state_output", "type": "multi_dof_joint_state", "config": "bodies.json"}
  ]
}
JSON
```

## 2. クラスを継承する

### 2.1 入力を受け取る

`ButtonSource` は、外から来た入力を 1 回だけ渡します。何も来ていなければ、空の結果を返します。
`poll()` では待ちません。別のスレッドから `press()` が呼ばれてもよいように、`atomic` で受けます。
入力をネットワークから受ける時も、変わるのはこのクラスの受け取り方だけです。

`source_id()` に同じ名前を返す Controller に、この入力が渡ります。

```bash
cat > box.hpp <<'CPP'
#pragma once

#include "hakoniwa/robot_runtime/runtime/controller/controller.hpp"
#include "hakoniwa/robot_runtime/runtime/source/command_source.hpp"

#include <atomic>

namespace box_robot {

namespace rr = hakoniwa::robot_runtime::runtime;

inline constexpr char source_name[] = "button";
inline constexpr char controller_name[] = "box_controller";

class ButtonInput final : public rr::IControllerInput {
public:
    explicit ButtonInput(rr::ControllerInputMetadata metadata) : metadata_(std::move(metadata)) {}
    const rr::ControllerInputMetadata& metadata() const noexcept override { return metadata_; }
    std::string_view type_name() const noexcept override { return "box_robot/Button"; }

private:
    rr::ControllerInputMetadata metadata_;
};

class ButtonSource final : public rr::ICommandSource {
public:
    static void press() { pressed_ = true; }

    std::string_view id() const noexcept override { return source_name; }
    rr::CommandSourcePollResult poll(const rr::RuntimeStepContext& context) override
    {
        if (!pressed_.exchange(false)) {
            return {nullptr, {source_name, rr::ComponentState::WaitingForInput, {}}};
        }
        const auto now = context.simulation_time_usec;
        rr::ControllerInputMetadata metadata {source_name, ++sequence_, now, now + context.delta_time_usec};
        return {std::make_shared<ButtonInput>(std::move(metadata)), {source_name, rr::ComponentState::Ready, {}}};
    }
    void reset() noexcept override { pressed_ = false; }

private:
    inline static std::atomic_bool pressed_ {false};
    std::uint64_t sequence_ {};
};
CPP
```

この例のボタンはプロセスに 1 つです。同じプロセスで Runtime を 2 つ作る時は、Runtime ごとに分けてください。

### 2.2 何をするか決める

`BoxController` は、毎ステップ `RobotState` を受け取ります。
箱がない間は、遠くの高い所に毎ステップ置き直します。こうすると、どこにもぶつからず、見えません。
落とす時は 1 回だけ置きます。次のステップからは何もしないので、箱は物理のとおりに落ちます。

- `position` は箱の body の原点です。`linear_velocity` は世界の座標、`angular_velocity` は箱の座標で書きます。
- 走っている台車に載せるので、台車の速度を箱にも渡します。
- モータへの指令は出しません。`commands` が空なので、モータの指令の選び方には影響しません。

`RobotState` が要らない動作なら、`IController` の代わりに `IDirectiveController` を継承します。

```bash
cat >> box.hpp <<'CPP'

class BoxController final : public rr::IController {
public:
    std::string_view id() const noexcept override { return controller_name; }
    std::string_view source_id() const noexcept override { return source_name; }
    bool accepts(const rr::IControllerInput& input) const noexcept override
    {
        return dynamic_cast<const ButtonInput*>(&input) != nullptr;
    }
    rr::ControllerOutput update(std::shared_ptr<const rr::IControllerInput> input,
        const rr::RobotState& state, const rr::RuntimeStepContext& context) override
    {
        rr::ControllerOutput output;
        output.controller_id = controller_name;
        output.status = {controller_name, rr::ComponentState::Ready, {}};

        const bool drop = input && !present_;
        if (input) {
            present_ = !present_;
        }
        if (present_ && !drop) {
            return output;
        }
        auto& motion = output.operations.body_motions.emplace_back();
        motion.body = "box";
        motion.created_at_usec = context.simulation_time_usec;
        motion.position = {100, 100, 50};
        if (drop) {
            const auto& cart = body(state, "body/cart");
            motion.position = {cart.position.x, cart.position.y, cart.position.z + 0.15};
            motion.linear_velocity = cart.linear_velocity;
        }
        return output;
    }
    void reset(const rr::RobotState&) override { present_ = false; }

private:
    static const rr::BodyState& body(const rr::RobotState& state, std::string_view id)
    {
        for (const auto& body : state.bodies) {
            if (body.body_id == id) {
                return body;
            }
        }
        throw std::runtime_error("no state " + std::string(id));
    }

    bool present_ {};
};

} // namespace box_robot
CPP
```

## 3. 作って渡す

`RuntimeParts` に自分の部品を入れ、`embedded::create()` に渡します。
モータの指令を受ける標準の Controller と、C API に状態を出す標準の部品は、Runtime が自分で足します。

```bash
cat > create.cpp <<'CPP'
#include "box.hpp"

#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"

namespace embedded = hakoniwa::robot_runtime::embedded;

int32_t hako_robot_runtime_create(const char* manifest_path, HakoRobotRuntime** out)
{
    embedded::RuntimeParts parts;
    parts.sources.push_back(std::make_shared<box_robot::ButtonSource>());
    parts.controllers.push_back(std::make_shared<box_robot::BoxController>());
    return embedded::create(manifest_path, std::move(parts), out);
}

// ボタンを押す口。このロボットだけの関数
extern "C" HAKO_ROBOT_RUNTIME_API void box_robot_press(void)
{
    box_robot::ButtonSource::press();
}
CPP
```

渡せる部品は、ほかに 2 つあります。

| 部品 | いつ使うか |
|---|---|
| `parts.publishers`（`IStatePublisher`） | 毎ステップの状態を、自分の所へ送る |
| `parts.image_renderer` | カメラのセンサの絵を、自分の描き方で描く |

- Controller からモータへ指令を出す時は、呼ぶ側が指令を書くモータとは別のモータにします。同じステップで 1 つのモータに指令が 2 つ来ると、どちらも使いません。速度と力のモータへの指令は 0 になり、位置のモータは今の位置に留まります。エラーにはなりません。
- 部品を作る途中で例外が出るなら、`embedded::creation_error()` で返します。C API の外へ例外を出しません。

## 4. リンクする

標準のライブラリの設定から、ソース、定義、インクルード、リンクの一覧を受け取ります。自分では書き写しません。
自分のソースを足し、同じ設定で全部を一緒にコンパイルします。

- `COMPILE_DEFINITIONS` は Runtime の部品と必ず同じにします。`RobotState` などは、定義によって中身の並びが変わります。
  **インストール済みのライブラリに、自分のクラスだけを足すことはできません。**
- 標準の `hako_robot_runtime_create` は 1 つのファイル（`HAKO_RUNTIME_EMBEDDED_CREATE_SOURCE`）に入っています。それを外し、自分の `create.cpp` を入れます。
- `HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE` は、箱を動かす機能（mirror）を使うための定義です。
- ライブラリの名前は標準と同じにします。呼ぶ側を作り直さずに替えられます。

```bash
cat > CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.21)
project(box_robot LANGUAGES C CXX)
set(HAKONIWA_ROBOT_RUNTIME_ROOT "" CACHE PATH "Robot Runtime source")
set(MUJOCO_ROOT "" CACHE PATH "MuJoCo SDK root (include/, lib/)")

# 下の add_subdirectory() とこのディレクトリの両方から見えるように、MuJoCo はここで用意する
set(CMAKE_FIND_PACKAGE_TARGETS_GLOBAL ON)
file(READ "${HAKONIWA_ROBOT_RUNTIME_ROOT}/MUJOCO_VERSION.txt" mujoco_version)
string(STRIP "${mujoco_version}" mujoco_version)
find_library(BOX_MUJOCO_LIBRARY NAMES "mujoco.${mujoco_version}" "libmujoco.so.${mujoco_version}"
  PATHS "${MUJOCO_ROOT}/lib" REQUIRED NO_DEFAULT_PATH)
add_library(mujoco::mujoco UNKNOWN IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${BOX_MUJOCO_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_ROOT}/include")
find_package(Threads REQUIRED)

# 標準のライブラリは設定を受け取るためだけに読む。ビルドはしない
add_subdirectory("${HAKONIWA_ROBOT_RUNTIME_ROOT}" runtime EXCLUDE_FROM_ALL)
include("${HAKONIWA_ROBOT_RUNTIME_ROOT}/cmake/HakoniwaRobotRuntimeSources.cmake")
foreach(property SOURCES COMPILE_DEFINITIONS INCLUDE_DIRECTORIES LINK_LIBRARIES)
  get_target_property(standard_${property} hakoniwa_robot_runtime ${property})
endforeach()

list(REMOVE_ITEM standard_SOURCES "${HAKO_RUNTIME_EMBEDDED_CREATE_SOURCE}")

add_library(box_robot SHARED ${standard_SOURCES} ${HAKO_RUNTIME_PLANT_DIRECTIVE_MANIFEST_SOURCES} create.cpp)
target_compile_features(box_robot PRIVATE cxx_std_20)
target_compile_definitions(box_robot PRIVATE
  ${standard_COMPILE_DEFINITIONS} ${HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE}=1)
target_include_directories(box_robot PRIVATE ${standard_INCLUDE_DIRECTORIES}
  PUBLIC "${HAKO_RUNTIME_INCLUDE_DIR}")
target_link_libraries(box_robot PRIVATE ${standard_LINK_LIBRARIES})
set_target_properties(box_robot PROPERTIES
  OUTPUT_NAME hakoniwa_robot_runtime
  BUILD_RPATH "${MUJOCO_ROOT}/lib"
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON)

add_executable(run_box main.c)
target_link_libraries(run_box PRIVATE box_robot)
CMAKE
```

## 5. 呼ぶ

呼ぶ側が使うのは、標準の C API と、ボタンの `box_robot_press()` だけです。
台車を走らせ、1 秒で箱を落とし、2.5 秒で消します。

```bash
cat > main.c <<'C'
#include <hakoniwa/robot_runtime/embedded/runtime.h>
#include <stdio.h>
#include <stdlib.h>

void box_robot_press(void);

static void check(int32_t result)
{
    if (result != HAKO_ROBOT_RUNTIME_OK) {
        fprintf(stderr, "%s\n", hako_robot_runtime_last_error());
        exit(1);
    }
}

static HakoRobotRuntimeBodyStateV1 body(HakoRobotRuntime* runtime, const char* name)
{
    const HakoRobotRuntimeIo* io = NULL;
    HakoRobotRuntimeBodyStateV1 state = {0};
    check(hako_robot_runtime_find_io(runtime, HAKO_ROBOT_RUNTIME_IO_BODY_STATE, name, &io));
    check(hako_robot_runtime_read(runtime, io, HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, &state, sizeof(state)));
    return state;
}

static void show(HakoRobotRuntime* runtime, const char* when)
{
    HakoRobotRuntimeBodyStateV1 cart = body(runtime, "body/cart");
    HakoRobotRuntimeBodyStateV1 box = body(runtime, "body/box");
    printf("%-8s cart x %.2f  box x %.2f z %.2f\n", when, cart.position_m[0], box.position_m[0], box.position_m[2]);
}

int main(int argc, char** argv)
{
    HakoRobotRuntime* runtime = NULL;
    const HakoRobotRuntimeIo* drive = NULL;
    HakoRobotRuntimeActuatorCommandV1 speed = {HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 5.0};

    check(hako_robot_runtime_create(argc > 1 ? argv[1] : "manifest.json", &runtime));
    check(hako_robot_runtime_find_io(runtime, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, "drive", &drive));
    check(hako_robot_runtime_write(runtime, drive, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, &speed, sizeof(speed)));

    check(hako_robot_runtime_step(runtime, 1000));
    show(runtime, "driving");
    box_robot_press();
    check(hako_robot_runtime_step(runtime, 1));
    show(runtime, "dropped");
    check(hako_robot_runtime_step(runtime, 1499));
    show(runtime, "carried");
    box_robot_press();
    check(hako_robot_runtime_step(runtime, 1));
    show(runtime, "removed");
    hako_robot_runtime_destroy(runtime);
    return 0;
}
C
```

ビルドして動かします。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DHAKONIWA_ROBOT_RUNTIME_ROOT="$RUNTIME" \
  -DHAKONIWA_MUJOCO_ROBOTS_ROOT="$MUJOCO_ROBOTS" \
  -DHAKONIWA_SENSOR_ADAPTER_ROOT="$SENSOR_ADAPTER" \
  -DMUJOCO_ROOT="$MUJOCO_ROOT"
cmake --build build --target run_box -j 4
./build/run_box manifest.json
```

```text
driving  cart x 0.19  box x 100.00 z 50.00
dropped  cart x 0.19  box x 0.19 z 0.20
carried  cart x 0.50  box x 0.50 z 0.15
removed  cart x 0.51  box x 100.00 z 50.00
```

`carried` で箱の `x` が台車と同じくらい進んでいれば、荷台に載って運ばれています。

## 6. Runtime の版を上げる時

使う Runtime のコミットを固定してください。版を上げたら、ビルドし直して動かします。
公開の形が変わった所は、コンパイルのエラーで分かります。
