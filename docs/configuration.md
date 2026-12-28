# Robot Runtime Configuration Contract

この文書は、`hakoniwa-robot-runtime` が解釈する設定ファイルの **format / semantics / validation contract** を説明する正本です。

Robot Pack / Application は、各ロボット固有の値を持つ設定インスタンスを所有します。一方、`asset-manifest.json`、Runtime config、actuator / controller / state-output config が **何を意味し、どの参照関係を満たす必要があるか** は本 Runtime の責務です。

```text
Robot Runtime
  owns:
    - configuration format / semantics
    - path resolution rules
    - component cross-reference rules
    - Runtime-side validation

Robot Pack / Application
  owns:
    - concrete robot model
    - concrete config instances / values
    - Recipe / Launcher / demo
    - robot-specific extensions
```

JSON Schema は構文・型・必須項目の静的検証を補助します。Runtime 実装はこれに加えて、ファイル存在、component 間参照、PDU binding、joint / actuator 対応、値の意味的整合などを実行時に検証します。

## 1. Configuration 全体像

Runtime の入口は Asset Manifest です。

```text
asset-manifest.json
  |
  +-- model --------------------------> physical model
  +-- pdu_def ------------------------> PDU definition
  +-- endpoint -----------------------> Hakoniwa PDU Endpoint config
  +-- runtime_config -----------------> Runtime common config
  |
  +-- components[]
       |
       +-- actuator ------------------> actuator config
       +-- controller ----------------> controller config
       +-- state_output --------------> state output config
```

`ManifestFactory` は Asset Manifest の top-level path を解決し、`RuntimeFactory` に Runtime 固有の定義を渡します。

## 2. Asset Manifest

<a id="21-必須-top-level-fields"></a>

### 2.1 基本項目

現在の Runtime は次の項目を必須とします。

| field | 意味 |
| --- | --- |
| `name` | Asset / Robot の論理名 |
| `model` | physical model file への path |
| `pdu_def` | PDU definition file への path |
| `endpoint` | Endpoint config file への path |
| `runtime_config` | Runtime common config file への path |
| `components` | Runtime component 定義の配列 |

`model` / `pdu_def` / `endpoint` / `runtime_config` の相対 path は **Asset Manifest 自身のディレクトリ** を基準に解決します。参照先は通常ファイルとして存在する必要があります。

`model` はMuJoCo XML (`.xml`) またはコンパイル済みMuJoCo Binary
(`.mjb`)を指定できます。大規模な都市モデルなど、起動時のXML解析コストが
大きい場合はMJBを推奨します。MJBは生成に使用したMuJoCoと実行時MuJoCoの
互換性が必要です。したがってApplication/Recipeは、実行バイナリがリンクする
MuJoCoでXMLをMJBへ変換し、同じライブラリで再ロード検証したartifactを
manifestへ設定してください。Runtimeは拡張子とファイル存在を起動準備時に
検証し、MuJoCo adapterは`.xml`を`mj_loadXML()`、`.mjb`を`mj_loadModel()`で
読み込みます。

`$schema`、`schema_version`、`description` 等の metadata を付与しても構いませんが、現在の Runtime 実装が直接意味解釈する必須 field は上表です。

任意の項目として `robots` があります（2.4 節）。以前の `services` の一覧は `robots` に置き換わり、書くと起動を断ります。

<a id="22-components"></a>

### 2.2 `components[]` の共通項目

`kind` と `type` の組合せでコンポーネントの種類を指定し、`config` にその種類に対応する設定ファイルを指定します。

各 component は少なくとも次を持ちます。

| field | 意味 |
| --- | --- |
| `id` | manifest 内で一意の component ID |
| `kind` | `actuator` / `controller` / `state_output` 等の分類 |
| `type` | Runtime が解釈する component type |
| `config` | component config file への path |
| `pdu_robot` | PDU binding に使用する robot 名。現在の標準 actuator / controller / state-output で使用 |

`config` の相対 path は **Asset Manifest のディレクトリ** を基準に解決します。

`id` は manifest 内で重複できません。

<a id="23-現在の標準-component-type"></a>

### 2.3 `kind` / `type` 一覧

Runtime が現在標準で解釈する主な component は次です。

| `kind` | `type` | 設定の詳細 |
| --- | --- | --- |
| `actuator` | `joint_position_actuator` | [3.1 actuator](#31-actuator) |
| `actuator` | `joint_velocity_actuator` | [3.1 actuator](#31-actuator) |
| `actuator` | `joint_torque_actuator` | [3.1 actuator](#31-actuator) |
| `controller` | `joint_trajectory_controller` | [3.2.1 joint_trajectory_controller](#321-joint_trajectory_controller) |
| `controller` | `joy_manual_controller` | [3.2.2 joy_manual_controller](#322-joy_manual_controller) |
| `controller` | `ackermann_controller` | [3.2.3 ackermann_controller](#323-ackermann_controller) |
| `controller` | `mirror_body` | [3.2.4 mirror_body](#324-mirror_body) |
| `controller` | `geom_friction` | [3.2.5 geom_friction](#325-geom_friction) |
| `state_output` | `joint_state` | [3.3.1 joint_state](#331-joint_state) |
| `state_output` | `multi_dof_joint_state` | [3.3.2 multi_dof_joint_state](#332-multi_dof_joint_state) |
| `state_output` | `impulse_collision` | [3.3.3 impulse_collision](#333-impulse_collision) |
| `sensor` | `sensor_instances` | [3.4 センサ](#34-センサopt-in) |
| `state_output` | `sensor_output` | [3.4 センサ](#34-センサopt-in) |

Robot Pack 固有の component type は上位側で追加できますが、Runtime core の標準 contract とは分けて管理します。

`ackermann_controller` と `multi_dof_joint_state` の実装は mobile-base
extensionです。これらを使うApplicationのビルドだけが
`HAKONIWA_ROBOT_RUNTIME_ENABLE_MOBILE_BASE=1` を定義し、対応するsourceと
PDU adapterをリンクします。定義しない既存Applicationには、Ackermann固有の
link dependencyやmanifest解釈を追加しません。

`mirror_body`、`impulse_collision`、`geom_friction` も同様のopt-in extension
（Plant Directive extension）です。利用するApplicationだけが
`HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE=1` を定義し、対応するsource、
controller、publisher、Endpoint adapterをリンクします。未定義または `0` の
ビルドでは、これらのcomponentは解釈されません。

`sensor_instances` と `sensor_output` もopt-in extension（センサ）です。利用する
Applicationだけが `HAKONIWA_ROBOT_RUNTIME_ENABLE_SENSOR=1` を定義し、センサの
実装のライブラリをリンクします。未定義または `0` のビルドでこれらのcomponentを
書くと、起動時に止まります。

<a id="24-services"></a>

### 2.4 `robots`（非同期 RPC のサービス）

`robots` に、このアセットで RPC を受け付けるロボットを並べます。
pub/sub だけのロボットは `components` で設定し、`robots` は省略できます。
サービスが 0 件なら、core-pro のサービスは初期化しません。
マニフェスト直下の旧キー `services` は `robots` に置き換わりました。
設計は [design-async-rpc.md](design-async-rpc.md) を見てください。

```json
"robots": [
  { "name": "Car-1", "builtin": "ackermann_step",
    "services": [{ "name": "CarService/AckermannStep/Car-1", "lockstep": true }] },
  { "name": "Person-1", "builtin": "person_step",
    "services": [{ "name": "PersonService/PersonStep/Person-1", "lockstep": true }] }
]
```

| field | 意味 |
| --- | --- |
| `name` | 一意なロボット名。PDU のロボット名と同じ |
| `builtin` / `plugin` | どちらか一方を指定。組み込みは `ackermann_step`（車）または `person_step`（人） |
| `services[].name` | core-pro に登録するサービス名。全ロボットで一意 |
| `services[].type` | 生成器に渡す RPC 型（任意）。形式は `package/Service` |
| `services[].lockstep` | `true` ならロックステップ（既定 `false`） |

組み込みのサービス名は `CarService/AckermannStep/<ロボット名>` または
`PersonService/PersonStep/<ロボット名>` です。
サービス番号は各ロボットの `services` 内の位置で、0 から始まります。

- core-pro のサービスの定義（`service.json`）は、`tools/gen_rpc_service_config.py --car <name> --person <name> --pdu-config <pdu_def> --output <file>` で、同じ名前から作れます。1 つのサービスに、クライアントは 1 つです（`maxClients: 1`。core-pro のサーバは 1 度に 1 クライアントの番しか読まないため。hakoniwalab/hakoniwa-core-pro#115）。
- **ロックステップのサービス**：物理のステップは、要求が来たときに進みます。ステップの門は、PDU のロックステップの入力と同じものです（両方そろうまで待つ）。サービスは 0 ステップで終わり、応答は物理の後の状態です。クライアントは、応答を受けてから次の要求を送ります（応答の前に次の要求を送るのは誤り）。
- ステップを待っている要求にキャンセルが来たら、物理のステップを使わずに CANCELED で応えます。応答の中身は読まないでください。
- **車の摩擦**：`AckermannStep` の要求の `tire_friction` が 0 より大きいとき、その車の 4 輪の摩擦を、そのステップの最初の刻みからその値にします。0 以下なら変えません（hakoniwa-pdu-registry `428115b` 以降、`hakoniwa-pdu` 1.7.1 以降）。
- 要るもの：hakoniwa-core-pro は #123 を含む版（途中の知らせで要求が終わらない）。

#### 共有ライブラリのサービスプラグイン

```json
"robots": [
  { "name": "SO101", "plugin": { "library": "libmy_servoj.so" }, "priority": 16,
    "services": [
      { "name": "ArmService/ServoJ/SO101" },
      { "name": "ArmService/Stop/SO101" },
      { "name": "ArmService/GetAngle/SO101" }
    ] }
]
```

`plugin.library` の相対パスはマニフェストのディレクトリから解決します。
`plugin.config` はプラグインに渡す JSON 値で、既定は `{}` です。
`priority` は共有ライブラリのロボットだけに指定できる 32 ビット符号付き整数で、既定は `16` です。

宣言 JSON は関数テーブルの `declaration_json` に入ります。
`service_types` は、Core の `service.json` で各サービスの `type` に指定する RPC 型の配列です。
Plant 操作を出すプラグインは、`plant_operations` に `surface_friction`、`body_motion`、`humanoid_motion` のうち使うものを並べます。
宣言が無い場合、対応する RPC 型が無い場合、または Plant が宣言された操作を扱えない場合は起動が止まります。
実装と設定の手順は [howto-add-async-service.md](howto-add-async-service.md) を参照してください。

## 3. Component Config — `components[].config` の内容

<a id="4-scalar-joint-actuator-config"></a>

### 3.1 `actuator`

標準 scalar actuator config は次の3領域を持ちます。

```json
{
  "spec": {
    "joint_name": "joint1",
    "type": "position",
    "limit": { "lower": -3.14, "upper": 3.14 }
  },
  "mjcf_binding": {
    "actuator_name": "joint1_motor"
  },
  "pdu_config": {
    "pdu_name": "actuator/joint1/command",
    "update_rate_hz": 50,
    "message_type": "std_msgs/Float64"
  }
}
```

<a id="41-spec"></a>

#### `spec`

| field | 意味 |
| --- | --- |
| `joint_name` | physical joint 名 |
| `type` | command semantics |
| `limit` | Plant 入口で適用する command limit |

component type と `spec.type` は次の組合せで一致する必要があります。

| component type | `spec.type` | limit |
| --- | --- | --- |
| `joint_position_actuator` | `position` | `lower`, `upper` |
| `joint_velocity_actuator` | `velocity` | 正の `velocity` |
| `joint_torque_actuator` | `torque` | 正の `effort` |

position の `lower < upper`、velocity / effort の magnitude は正の有限値である必要があります。

同じ physical `joint_name` に複数の標準 scalar actuator component を割り当てることはできません。

<a id="42-mjcf_binding"></a>

#### `mjcf_binding`

`mjcf_binding.actuator_name` は Runtime actuator と MuJoCo actuator を対応付けます。

省略時は現在 `joint_name` を actuator 名として使用します。

この field の意味は現在の MuJoCo adapter に依存します。Runtime core 自体の logical actuator ID と physical backend の binding は分離されています。

<a id="43-pdu_config"></a>

#### `pdu_config`

標準 scalar actuator command は `std_msgs/Float64` を使用します。

| field | contract |
| --- | --- |
| `pdu_name` | `pdu_robot` 内に存在する PDU channel 名 |
| `message_type` | `std_msgs/Float64` |
| `update_rate_hz` | 正の有限値 |

Runtime は PDU definition と照合し、対象 channel の存在、message type、必要最小 PDU size を検証します。

現在 scalar `Float64` channel は 32 byte 以上を要求します。

<a id="44-json-schema-の配置"></a>

#### JSON Schema の配置

Joint actuator schema は現在 `hakoniwa-mujoco-robots` 側にも既存 contract として配置されています。

```text
config/actuator/schema/joint-actuator.schema.json
```

Runtime が実際に解釈する actuator semantics と cross-reference validation は本 Runtime の contract です。Schema ownership / 配置の整理は別途段階的に行います。

### 3.2 `controller`

<a id="5-jointtrajectory-controller-config"></a>

#### 3.2.1 `joint_trajectory_controller`

標準 JointTrajectory Controller の例:

```json
{
  "$schema": "https://hakoniwa.dev/schemas/robot-arm-joint-trajectory-controller.schema.json",
  "input": {
    "pdu_name": "joint_trajectory",
    "update_rate_hz": 50,
    "message_type": "trajectory_msgs/JointTrajectory"
  },
  "joints": [
    { "name": "joint1", "actuator": "joint1" },
    { "name": "joint2", "actuator": "joint2" }
  ]
}
```

<a id="51-input"></a>

##### `input`

| field | contract |
| --- | --- |
| `pdu_name` | JointTrajectory input channel |
| `message_type` | `trajectory_msgs/JointTrajectory` |
| `update_rate_hz` | 正の有限値 |

<a id="52-joints"></a>

##### `joints`

各 entry は外部から見える joint 名と actuator component ID を結びます。

```text
JointTrajectory joint name
          |
          v
joints[].name
          |
          +--> joints[].actuator
                    |
                    v
             actuator component ID
```

次を満たす必要があります。

- `joints` は1件以上
- `name` は controller 内で一意
- `actuator` は controller 内で一意
- `actuator` は manifest 内の既知 scalar actuator component を参照
- PDU definition 上の channel type が `trajectory_msgs/JointTrajectory`

Schema:

```text
schemas/components/joint-trajectory-controller.schema.json
```

<a id="6-joy-manual-controller-config"></a>

#### 3.2.2 `joy_manual_controller`

標準 Joy Manual Controller は、logical Joy layout と joint binding を組み合わせます。

```text
Joy PDU
  |
  v
logical Joy layout
  |
  +-- axes[] / buttons[]
  |
  v
manual controller banks
  |
  v
trajectory joint name
  |
  v
scalar actuator
```

主な領域:

```json
{
  "schema_version": 1,
  "id": "manual-jog-v1",
  "joy_layout": "path/to/logical-joy-v1.json",
  "input": {
    "pdu_name": "joy",
    "message_type": "sensor_msgs/Joy",
    "update_rate_hz": 20.0,
    "timeout_sec": 0.25
  },
  "spec": {
    "manual_enable_button": "l1",
    "quit_button": "options",
    "deadzone": 0.10,
    "expo": 0.35,
    "banks": []
  }
}
```

<a id="61-joy_layout"></a>

##### `joy_layout`

`joy_layout` の相対 path は **Manual Controller config 自身のディレクトリ** を基準に解決します。

現在の Runtime は layout に次を要求します。

- `schema_version: 1`
- `axes`: string の配列
- `buttons`: string の配列
- axis 名 / button 名は空文字不可・重複不可

<a id="62-input"></a>

##### `input`

| field | contract |
| --- | --- |
| `pdu_name` | Joy input channel |
| `message_type` | `sensor_msgs/Joy` |
| `update_rate_hz` | 正の有限値 |
| `timeout_sec` | 正の有限値。microsecond 表現へ変換可能 |

Runtime は Joy layout の axis / button 数から必要最小 PDU size を算出して PDU definition と照合します。

<a id="63-spec"></a>

##### `spec`

- `manual_enable_button` は Joy layout の既知 button
- `quit_button` は Joy layout の既知 button
- `deadzone` は `0 <= deadzone < 1`
- `expo` は `0 <= expo <= 1`
- `banks` は1件以上
- `select_button: null` の default bank は **ちょうど1件**
- 非 null の `select_button` は Joy layout の既知 button

各 binding は次を満たします。

- `axis` は Joy layout の既知 axis
- `joint` は JointTrajectory Controller が定義する既知 joint
- `velocity_rad_s` は正の有限値
- `invert` は任意の boolean

現在 Manual Controller は JointTrajectory Controller の joint-to-actuator mapping を利用して manual command の actuator を決定します。

Schema:

```text
schemas/components/joy-manual-controller.schema.json
```

<a id="323-ackermann_controller"></a>

#### 3.2.3 `ackermann_controller`

`ackermann_msgs/AckermannDrive` の速度と中央操舵角を、左右の steering
position actuator と左右の drive velocity actuator へ変換します。車両寸法と
4つの actuator component ID は controller config が保持します。

```json
{
  "input": {
    "pdu_name": "ackermann_command",
    "message_type": "ackermann_msgs/AckermannDrive",
    "update_rate_hz": 50.0,
    "timeout_sec": 0.25
  },
  "geometry": {
    "wheelbase_m": 1.55,
    "track_width_m": 1.04,
    "wheel_radius_m": 0.25,
    "max_steering_angle_rad": 0.70,
    "max_wheel_angular_velocity_rad_s": 20.0
  },
  "actuators": {
    "steering_left": "car_1_steering_left",
    "steering_right": "car_1_steering_right",
    "drive_left": "car_1_drive_left",
    "drive_right": "car_1_drive_right"
  }
}
```

`update_rate_hz` は入力producerに期待する公称レートを記録し、設定値が正の有限値
であることを検証するためのcontractです。Ackermann source/controllerをその周波数へ
rate-limitする値ではありません。Runtimeは各physics stepで最新入力をpollし、最後に
受信したcommandを`timeout_sec`まで有効として扱います。実際の送信周期はproducer側、
physics周期とwall-clock pacingはPlant/Runner側がそれぞれ所有します。

複数の Ackermann controller は同じ Runtime control group に属します。車両間で
actuator ID が重複しなければ、各controllerのcommandは同時に選択され、1回の
MuJoCo world stepで全車両が更新されます。

<a id="324-mirror_body"></a>

#### 3.2.4 `mirror_body`

外部Plantが所有するbodyのpose / velocityを、本RuntimeのMuJoCo
freejointへ反映します。Mirror commandはArbiterを経由しません。

```json
{
  "$schema": "https://hakoniwa.dev/schemas/mirror-body-controller.schema.json",
  "schema_version": 1,
  "spec": {
    "mirror_id": "Drone-1"
  },
  "input": {
    "pose": {
      "pdu_name": "pos",
      "message_type": "geometry_msgs/Twist"
    },
    "velocity": {
      "pdu_name": "velocity",
      "message_type": "geometry_msgs/Twist",
      "frame": "body"
    }
  },
  "mjcf_binding": {
    "freejoint": "drone_1_freejoint",
    "contact_bodies": [
      {"body_id": "Car-1", "mjcf_freejoint": "car_1_base_freejoint"}
    ]
  }
}
```

`input` を省略すると、MirrorはPlantに登録するだけで、pluginが発行する
`body_motion` operationで移動します。この場合、Manifest componentの
`pdu_robot` も省略できます。`input` を指定すると、従来どおりPDUで
pose / velocityを受信します。

embedded Runtimeでは `HAKONIWA_ROBOT_RUNTIME_ENABLE_PLANT_DIRECTIVE` を有効にし、`input` を省略します。
`RuntimeParts` で渡したcontrollerが `body_motion` を発行してMirrorを移動します。

- `input` を指定した場合、`pose` は必須です。`Twist.linear` をposition、`Twist.angular` を
  XYZ Euler angleとして扱います。
- `velocity` は任意です。指定時は `frame` に `world` または `body` を
  明示します。外部Droneとの標準契約、およびDrone Core / Proの `velocity`
  PDUは `body` です。Runtimeは
  MuJoCo freejoint用のworld-frame並進速度 / body-frame角速度へ正規化します。
  省略時はposeのPlant simulation-time差分から並進・角速度を推定します。
- `contact_bodies` はImpulse対象となるlocal physical bodyを明示します。
  ここに無いEnvironmentや他Mirrorとの接触はImpulse対象になりません。

Schema:

```text
schemas/components/mirror-body-controller.schema.json
```

<a id="325-geom_friction"></a>

#### 3.2.5 `geom_friction`

`std_msgs/Float64` PDUで受信したsliding frictionを、指定したMuJoCo geomへ
反映します（Plant Directive）。路面状態に応じたタイヤ摩擦の切替等に使用します。
commandはArbiterを経由しません。

Manifest component:

```json
{
  "id": "car-3-tire-friction",
  "kind": "controller",
  "type": "geom_friction",
  "config": "config/car-3-tire-friction.json",
  "pdu_robot": "Car-3"
}
```

Component config:

```json
{
  "$schema": "https://hakoniwa.dev/schemas/geom-friction-controller.schema.json",
  "schema_version": 1,
  "spec": {
    "geoms": [
      "car_3_front_left_tire",
      "car_3_front_right_tire",
      "car_3_rear_left_tire",
      "car_3_rear_right_tire"
    ]
  },
  "input": {
    "pdu_name": "tire_friction",
    "message_type": "std_msgs/Float64"
  }
}
```

| field | contract |
| --- | --- |
| `schema_version` | 任意。指定時は `1` |
| `spec.geoms` | MuJoCo geom名の非空配列。各要素は非空文字列。同じgeomを複数の `geom_friction` componentから参照できない |
| `input.pdu_name` | `pdu_robot` 内の `std_msgs/Float64` channel（32 byte以上） |
| `input.message_type` | `std_msgs/Float64` |

- geom名はPlant構築時にMuJoCo modelで解決します。未知のgeom名は構成エラーです。
- Runtimeは `geom_priority` を変更しません。接触時にどのfrictionが使われるかは
  modelが決めます。MuJoCoは接触ペアのうちpriorityの高いgeomのfrictionを使用し、
  同priorityでは要素ごとの大きい方を使用します。タイヤのfrictionを有効にするには、
  asset / composerがタイヤgeomにWorldより高いpriority（例: `priority="1"`）を
  与えてください。
- 受信値は `geom_friction[3 * id]`（sliding）にのみ反映し、torsional /
  rollingは変更しません。値は次の受信まで持続し、Runtime resetで
  モデル既定値へ戻ります。
- NaN / Inf / 負値は拒否され、反映されません（controller statusは `Degraded`）。
- Runtimeはstep開始時に最新値を読み取ります。あるHakoniwa step中に書かれた値は
  次のphysics stepから適用されます。

Schema:

```text
schemas/components/geom-friction-controller.schema.json
```

### 3.3 `state_output`

<a id="7-jointstate-output-config"></a>

#### 3.3.1 `joint_state`

標準 state output は `sensor_msgs/JointState` を publish します。

```json
{
  "spec": {
    "type": "joint_state",
    "name": "joint_states",
    "joints": [
      { "name": "joint1" },
      { "name": "joint2" }
    ]
  },
  "mjcf_binding": {
    "joints": [
      { "name": "joint1", "mjcf_joint": "joint1" }
    ]
  },
  "pdu_config": {
    "pdu_name": "joint_states",
    "update_rate_hz": 50.0,
    "message_type": "sensor_msgs/JointState"
  }
}
```

<a id="71-specjoints"></a>

##### `spec.joints`

- 1件以上
- output joint name は重複不可
- 各 output joint は最終的に既知 scalar actuator の physical joint と対応する必要があります

<a id="72-mjcf_bindingjoints"></a>

##### `mjcf_binding.joints`

任意です。

指定した場合、output 上の `name` を physical MJCF joint 名へ変換します。

```text
output name
   |
   +--> mjcf_binding.joints[].mjcf_joint
             |
             v
       physical joint
             |
             v
       scalar actuator
```

binding が無い joint は、output `name` と physical joint 名が同一であるものとして解釈します。

<a id="73-pdu_config"></a>

##### `pdu_config`

| field | contract |
| --- | --- |
| `pdu_name` | JointState output channel |
| `message_type` | `sensor_msgs/JointState` |
| `update_rate_hz` | 正の有限値 |

Runtime は PDU definition 上の channel の存在と type を照合します。

JointState output schema は現在 `hakoniwa-mujoco-robots` 側にも既存 schema として配置されています。Runtime semantics と cross-reference validation は本 Runtime が所有します。

<a id="332-multi_dof_joint_state"></a>

#### 3.3.2 `multi_dof_joint_state`

1個以上のMuJoCo freejointから位置、Quaternion姿勢、world-frameの並進速度・
角速度を取得し、`sensor_msgs/MultiDOFJointState` の可変長配列としてpublishします。

```json
{
  "spec": {
    "frame_id": "world",
    "bodies": [
      {"name": "Car-1/base_link"},
      {"name": "Car-2/base_link"}
    ]
  },
  "mjcf_binding": {
    "bodies": [
      {"name": "Car-1/base_link", "mjcf_freejoint": "car_1_base_freejoint"},
      {"name": "Car-2/base_link", "mjcf_freejoint": "car_2_base_freejoint"}
    ]
  },
  "pdu_config": {
    "pdu_name": "visual_body_states",
    "message_type": "sensor_msgs/MultiDOFJointState",
    "update_rate_hz": 60.0
  }
}
```

速度（`twist`）は、同じメッセージの位置・姿勢と同じ点、同じ時刻の値です。

- 並進速度は、位置と同じbody原点の速度です（重心の速度ではありません）。
- 並進速度も角速度も、world-frameの軸で表します。
- 時刻はPlantのステップの後です。1ステップの位置の変化を時間幅で割った値と一致します。

`AckermannStep` の応答の `twist` と、組み込みRuntimeのbody状態も同じ値です。

PDUは車両種別を持ちません。名前とPDU channelからモデルを選択する責務は
Three.js等のapplication側に残します。

<a id="333-impulse_collision"></a>

#### 3.3.3 `impulse_collision`

`mirror_body` が検出したlocal physical bodyとの接触を
`hako_msgs/ImpulseCollision` として外部Plantへ送信します。

```json
{
  "$schema": "https://hakoniwa.dev/schemas/impulse-collision-output.schema.json",
  "schema_version": 1,
  "spec": {
    "mirror_component": "drone-1-mirror"
  },
  "pdu_config": {
    "pdu_name": "impulse",
    "message_type": "hako_msgs/ImpulseCollision"
  },
  "policy": {
    "restitution_coefficient": 0.3,
    "relative_normal_speed_threshold_mps": 0.2,
    "cooldown_sec": 0.1
  }
}
```

`spec.mirror_component` は同じManifestの `controller/mirror_body` component IDを
参照します。Impulseは接触開始時に1回だけ送信し、接触継続中は
再送信しません。`cooldown_sec` はPlant simulation timeで判定します。

Schema:

```text
schemas/components/impulse-collision-output.schema.json
```

### 3.4 センサ（opt-in）

センサは3つの設定で決まります。

| 設定 | 中身 | 仕様 |
| --- | --- | --- |
| センサの設定（`kind: sensor`、`type: sensor_instances`） | センサごとに、名前・種別・実装、MJCFへの取り付け（`mount`）、定義ファイルへの参照 | `schemas/components/sensor-instances.schema.json`、[sensor-pdu.md](sensor-pdu.md) |
| 定義ファイル（センサごと） | 誤差モデル（範囲、雑音、分解能、走査など）。Runtimeは中身を解釈せず、選んだ実装のアダプタが読む | hakoniwa-sensor-adapter の [センサの仕様](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/README.md) と [JSON Schema](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/schemas/sensor-definition.schema.json) |
| 出力の設定（`kind: state_output`、`type: sensor_output`） | どのセンサを、どのPDU（メッセージ型）で、どの周期で送るか | `schemas/components/sensor-output.schema.json`、[sensor-pdu.md](sensor-pdu.md) |

Asset Manifestの例:

```json
{
  "components": [
    {"id": "arm_sensors", "kind": "sensor", "type": "sensor_instances",
     "config": "config/sensors/sensors.json", "pdu_robot": "SO101"},
    {"id": "encoders_output", "kind": "state_output", "type": "sensor_output",
     "config": "config/sensors/encoders-output.json", "pdu_robot": "SO101"}
  ]
}
```

センサの設定の例（関節のエンコーダと、筐体に付けた2D LiDAR）:

```json
{
  "$schema": "https://hakoniwa.dev/schemas/sensor-instances.schema.json",
  "schema_version": 1,
  "sensors": [
    {"name": "shoulder_pan_encoder", "type": "joint", "implementation": "hakoniwa",
     "mount": {"mjcf_joint": "shoulder_pan"}, "definition": "feetech_sts3215.json"},
    {"name": "base_lidar", "type": "lidar", "implementation": "hakoniwa",
     "mount": {"mjcf_body": "lidar_housing", "position_m": [0, 0, 0.005],
               "orientation_deg": {"roll": 0, "pitch": 0, "yaw": 0}},
     "definition": "lds_01.json"}
  ]
}
```

出力の設定の例:

```json
{
  "$schema": "https://hakoniwa.dev/schemas/sensor-output.schema.json",
  "schema_version": 1,
  "sensors": ["shoulder_pan_encoder"],
  "pdu_config": {"pdu_name": "joint_states_measured",
                 "message_type": "sensor_msgs/JointState", "update_rate_hz": 50.0}
}
```

起動時に、次を確かめます。合わないときは理由を示して止まります。

- 実装が実装一覧（`catalog/sensor-implementations.json`）にあり、その種別を持ち、リンクされていること
- 定義ファイルの項目が、その実装・種別で使えること
- 取り付け先の関節・bodyがMJCFにあり、種別に合うこと
- 出力のメッセージ型とセンサの種別が合い、その名前のPDUチャンネルが同じ型であること

実装を替えるときは、センサの設定の `implementation` と `definition`（定義ファイル）だけを替えます。取り付けと出力の設定はそのままです。定義ファイルの書き方は実装ごとに違います。

| 実装 | 種別 | 定義ファイル |
|---|---|---|
| `hakoniwa` | 全種別 | hakoniwa-sensor-adapter の仕様の形式 |
| `reference` | `lidar`、`force_torque`、`joint`、`touch`、`rangefinder` | hakoniwa-sensor-adapter の仕様に従う。LiDAR は `scan_mode: "instant"` を書く。タッチは `measure` で押し込み量（`travel`）か接触力（`force`）を選び、`threshold` で押下と解除のしきい値を指定する |
| `airsim` | `imu`、`mag`、`baro`、`gps` | Project AirSim のセンサの JSON（hakoniwa-sensor-adapter-airsim の README）。`type` は Runtime の種別名（`imu`、`mag`、`baro`、`gps`）で書く |
| `gazebo` | `joint`、`force_torque`、`imu`、`mag`、`baro`、`gps` | Gazebo の SDFormat の `<sensor>` を 1 対 1 で JSON に写したもの（hakoniwa-sensor-adapter-gazebo の `tools/sdf_json.py` で変換）。`joint` は真値（Gazebo の JointStatePublisher と同じ）で、`update_rate` だけ |

`reference` は hakoniwa-sensor-adapter の参照実装です。真値を使い、定義で指定したときだけ誤差を加えます（`rangefinder` の `accuracy` と `range.resolution`）。アプリがソースから一緒にビルドします。

`airsim` は Project AirSim のモデルの式を書き直した軽い実装です（必要なのは C++17 と Boost のヘッダだけです）。フィルタ・遅れ・飽和は持たず、GPS は位置の誤差を出しません（精度の報告も無いので、NavSatFix の共分散は UNKNOWN）。アプリは、実装の名前とライブラリをビルドの設定で与えてリンクします。ロボットアームでの準備は [hakoniwa-robot-arm の「センサの実装を選ぶ準備」](https://github.com/hakoniwalab/hakoniwa-robot-arm/blob/main/docs/development/sensors.md) にあります（`hakoniwa` 実装のライブラリは箱庭ラボへの問い合わせ）。

<a id="3-runtime-config"></a>

## 4. Runtime Config — `runtime_config` の内容

Runtime common config は Asset Manifest の `runtime_config` から参照します。

現在の標準形式は次です。

```json
{
  "$schema": "https://hakoniwa.dev/schemas/robot-arm-actuator-runtime.schema.json",
  "actuators": {
    "joint1": { "command_timeout_sec": 0.1 },
    "joint2": { "command_timeout_sec": 0.1 }
  }
}
```

<a id="31-actuators"></a>

### 4.1 `actuators`

`actuators` は actuator component ID を key とする object です。

各 scalar actuator について `command_timeout_sec` が必要です。

```text
components[].id
      |
      +--------------------------+
                                 v
runtime_config.actuators.<id>.command_timeout_sec
```

`command_timeout_sec` は command の有効期限を simulation time で表します。正の有限値で、Runtime 内部の microsecond 表現へ変換可能である必要があります。

Runtime は独立した wall-clock を Source of Truth とせず、Plant の simulation time に基づいて command expiration を判定します。

### 4.2 `initial_body_poses`

`initial_body_poses`は、MuJoCo modelをロードした後にfreejointへ適用する
任意の初期姿勢です。大規模なMJBを再生成せず、車両などの開始位置を
実行ごとに変更する用途を想定しています。

```json
{
  "initial_body_poses": [
    {
      "mjcf_freejoint": "car_1_base_freejoint",
      "position_m": [7.5, -45.0, 6.25],
      "orientation_rpy_rad": [0.0, 0.0, -3.626]
    }
  ]
}
```

`position_m`と`orientation_rpy_rad`はMuJoCo world frameで指定します。
RuntimeはMJBを変更せず、指定した姿勢をdataの`qpos`へ設定して
`mj_forward()`を実行します。reset時は`mj_resetData()`後に再適用するため、
起動時だけでなくHakoniwa reset後も
同じ姿勢へ戻ります。対象jointはMuJoCo freejointでなければならず、同じ
freejointを複数回指定できません。

### 4.3 `person_initial_poses`

`person_initial_poses` は、PersonStep に bind する人の `turn_joint` qposへ
適用する任意の初期 world yaw です。角度は MuJoCo world frame の radianで
指定します。`turn_joint` の `ref` は0のままとし、Runtimeは起動時とreset後に
同じyawをqposへ設定します。これにより、Runtimeが読むworld yawとMuJoCoが
描画する身体の向きが一致します。

```json
{
  "person_initial_poses": [
    {"name": "Driver-1", "yaw_rad": -1.939759}
  ]
}
```

同じ人を複数回指定できません。ここにないPersonStep対象の初期yawは0です。

### 4.4 `sensors`（opt-in）

センサの乱数の種、世界が地球のどこにあるか、光線を投げるスレッドの数です。

- `seed`：センサごとの乱数の列は、この種とロボット名・センサ名から作ります。同じ種なら、同じ入力に対して同じ測定値になります。
- `world.origin`：MuJoCo の世界の原点の WGS-84 の位置（緯度・経度 [度]、海抜の高さ [m]）。GPS と気圧センサが使い、無いと起動時に止まります。世界の軸は x が北、y が西、z が上（NWU）です。ジオイドのモデルは持たないので、高さは楕円体からの高さとしても使います。
- `world.magnetic_field`：その場所の地磁気（強さ [nT]、偏角 [度、東が正]、伏角 [度、下向きが正]）。地磁気センサが使い、無いと起動時に止まります。地磁気のモデル（WMM など）からは計算しません。
- `world.atmosphere`：海面の気圧 [Pa] と気温 [°C]。省略すると標準大気（101325 Pa、15 °C）です。
- `ray_cast.threads`：距離のセンサ（LiDAR、距離計、深度カメラ）の光線を、登録したレイキャストのプロバイダが投げるときに使うスレッドの数（呼び出し側のスレッドを含む、0〜256）。0 か省略ならプロバイダが決めます（たとえば CPU のスレッドの数）。世界に 1 つの値で、全部の距離のセンサが共有します。速さだけが変わり、測定値は変わりません。プロバイダが環境変数 `HAKO_RAY_CAST_THREADS` を読む場合は、環境変数のほうが優先です。プロバイダを登録していないときは使いません。

```json
{
  "sensors": {
    "seed": 1,
    "world": {
      "origin": {"latitude_deg": 35.681236, "longitude_deg": 139.767125, "altitude_m": 40.0},
      "magnetic_field": {"intensity_nT": 46000.0, "declination_deg": -7.5, "inclination_deg": 49.5},
      "atmosphere": {"sea_level_pressure_pa": 101325.0, "sea_level_temperature_c": 15.0}
    },
    "ray_cast": {"threads": 8}
  }
}
```

センサを使わないビルドでこの欄を書くと、起動時に止まります。

Schema:

```text
schemas/runtime/actuator-runtime.schema.json
```

<a id="8-pdu-contract"></a>

## 5. PDU Contract

<a id="81-pdu-definition-format-の所有者"></a>

### 5.1 PDU definition format の所有者

PDU definition / PDU types の構文そのものは `hakoniwa-pdu-endpoint` 側で管理します。

Schema directory:

- https://github.com/hakoniwalab/hakoniwa-pdu-endpoint/tree/main/config/schema

現在の compact format に対応する主な schema:

- `pdudef.schema.json`
- `pdutypes.schema.json`

<a id="82-robot-runtime-が要求する-contract"></a>

### 5.2 Robot Runtime が要求する contract

`hakoniwa-pdu-endpoint` の schema は legacy / compact の双方を扱いますが、**現在の Robot Runtime の RuntimeFactory は compact PDU definition を要求します**。

概念例:

```json
{
  "paths": [
    { "id": "robot-pdutypes", "path": "robot-pdutypes.json" }
  ],
  "robots": [
    { "name": "Robot", "pdutypes_id": "robot-pdutypes" }
  ]
}
```

`pdutypes` は channel 配列です。

```json
[
  {
    "channel_id": 0,
    "pdu_size": 2048,
    "name": "joint_states",
    "type": "sensor_msgs/JointState"
  }
]
```

Runtime は component config の `pdu_robot` / `pdu_name` と PDU definition を cross-reference し、少なくとも次を確認します。

- `pdu_robot` が `robots[].name` に存在
- `robots[].pdutypes_id` が `paths[].id` に解決可能
- `paths[].path` の pdutypes JSON を読める
- `pdu_name` に対応する channel が存在
- channel `type` が component の期待 message type と一致
- `pdu_size` が component ごとの必要最小サイズ以上

`paths[].path` の相対 path は **PDU definition file のディレクトリ** を基準に解決します。

PDU format 自体の完全な仕様は `hakoniwa-pdu-endpoint` の schema を正本とし、本 Runtime ではここに複製しません。

<a id="9-endpoint-contract"></a>

## 6. Endpoint Contract

<a id="91-endpoint-config-format-の所有者"></a>

### 6.1 Endpoint config format の所有者

Endpoint / Cache / Comm の構文と transport-specific semantics は `hakoniwa-pdu-endpoint` の責務です。

Schema directory:

- https://github.com/hakoniwalab/hakoniwa-pdu-endpoint/tree/main/config/schema

主な schema:

- `endpoint_schema.json`
- `endpoint_container_schema.json`
- `cache_schema.json`
- `comm_schema.json`
- `pdudef.schema.json`
- `pdutypes.schema.json`

<a id="92-robot-runtime-側の扱い"></a>

### 6.2 Robot Runtime 側の扱い

Asset Manifest の `endpoint` は Endpoint config file を指します。

`ManifestFactory` は参照先の存在を確認した後、その path を `hakoniwa::pdu::Endpoint::open()` へ渡します。

```text
asset-manifest.endpoint
        |
        v
endpoint config path
        |
        v
hakoniwa::pdu::Endpoint::open()
```

そのため、次は `hakoniwa-pdu-endpoint` の責務です。

- `cache` config の構文 / semantics
- `comm` config の構文 / semantics
- SHM / TCP / Zenoh / MQTT 等の transport-specific option
- Endpoint config 内の相対 path 解決

Robot Runtime は Endpoint 内部設定を独自に再定義しません。

<a id="10-path-resolution-rules"></a>

## 7. Path Resolution Rules

Runtime と関連 subsystem の相対 path 基準をまとめます。

| path | 基準 directory |
| --- | --- |
| Asset Manifest の `model` | Asset Manifest directory |
| Asset Manifest の `pdu_def` | Asset Manifest directory |
| Asset Manifest の `endpoint` | Asset Manifest directory |
| Asset Manifest の `runtime_config` | Asset Manifest directory |
| `components[].config` | Asset Manifest directory |
| Manual Controller の `joy_layout` | Manual Controller config directory |
| compact PDU definition の `paths[].path` | PDU definition directory |
| Endpoint config の `cache` / `comm` / `pdu_def_path` | Endpoint config directory。詳細は `hakoniwa-pdu-endpoint` schema |

<a id="11-validation-boundary"></a>

## 8. Validation Boundary

<a id="111-json-schema-が担当するもの"></a>

### 8.1 JSON Schema が担当するもの

- JSON structure
- field type
- required property
- primitive range
- `additionalProperties` 制約等

<a id="112-runtime-semantic-validation-が担当するもの"></a>

### 8.2 Runtime semantic validation が担当するもの

- referenced file existence
- component ID uniqueness
- component type と actuator `spec.type` の整合
- actuator limit の意味的妥当性
- Runtime timeout と actuator ID の対応
- trajectory joint / actuator uniqueness
- referenced actuator existence
- Manual Joy layout と axis / button / bank の対応
- state-output joint と physical actuator の対応
- PDU robot / channel existence
- PDU message type consistency
- PDU minimum size

Schema validation が通っても Runtime semantic validation が失敗する場合があります。

<a id="12-最小構成例"></a>

## 9. 最小構成例

```text
robot/
├── asset-manifest.json
├── model.xml
└── config/
    ├── runtime.json
    ├── pdu/
    │   ├── robot-pdudef.json
    │   └── robot-pdutypes.json
    ├── endpoint/
    │   ├── robot_endpoint.json
    │   ├── cache_buffer.json
    │   └── comm_shm.json
    ├── actuator/
    │   └── joint/
    │       └── joint1.json
    ├── controller/
    │   └── trajectory.json
    └── sensors/
        └── joint_state.json
```

Asset Manifest:

```json
{
  "name": "Robot",
  "model": "model.xml",
  "pdu_def": "config/pdu/robot-pdudef.json",
  "endpoint": "config/endpoint/robot_endpoint.json",
  "runtime_config": "config/runtime.json",
  "components": [
    {
      "id": "joint1",
      "kind": "actuator",
      "type": "joint_position_actuator",
      "config": "config/actuator/joint/joint1.json",
      "pdu_robot": "Robot"
    },
    {
      "id": "trajectory_controller",
      "kind": "controller",
      "type": "joint_trajectory_controller",
      "config": "config/controller/trajectory.json",
      "pdu_robot": "Robot"
    },
    {
      "id": "joint_states",
      "kind": "state_output",
      "type": "joint_state",
      "config": "config/sensors/joint_state.json",
      "pdu_robot": "Robot"
    }
  ]
}
```

この example の具体値は Robot Pack が所有します。各 field の意味と cross-reference contract は本 Runtime が所有します。
