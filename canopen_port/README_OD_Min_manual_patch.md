## OD_Min 手工补丁说明（CANopenEditor bug 临时绕过）

### 硬件与 RAM（维护提示）

- **当前产品目标 MCU**：**STM32G474RBT6**（128 KB SRAM）。在此容量下，`0x2010` 最大 **1024 B** 块、`od_ext_registry` 双缓冲/逻辑块累积、CAN 驱动 **RX/TX 队列**（每槽 **64 B** FD 载荷定长）与 **FreeRTOS 堆**（默认 `configTOTAL_HEAP_SIZE=20480`）合计占用一般为 **可接受量级**；若以 **G474CB（32 KB SRAM）** 为基线，请用 **`.map`** 核对 `.bss`/堆剩余并酌情减小队列深度或块长度。
- **CubeMX**：`G4_OTA_APP.ioc` 若仍为 **G474CBTx**，迁移到 **RBT6** 时请同步改器件、链接脚本与堆配置。

### 背景
- 使用 CANopenEditor 修改 `0x2010`（OTA Data Block）的 `dataLength` 时遇到 bug，无法在工具里正确保存/生成。
- 为了让 PC 侧可以通过 SDO segmented / block transfer 发送大于 4 字节的数据，需要让 SDO server 侧有一个**非 0 且足够大**的 `dataLength` 用于长度一致性检查。
  - 说明：在 CANopenNode v4 的 OD 定义里，对象类型只有 `VAR/ARRAY/RECORD`（`ODT_VAR/ODT_ARR/ODT_REC`），**“DOMAIN 是数据类型，不是对象类型”**，所以 `0x2010` 在生成代码里仍会表现为 `ODT_VAR`。要实现“可变长度的大块写入”，关键在于：
    - OD 条目给出**最大长度**（`dataLength`）
    - SDO 传输时在 initiate 阶段带上**本次实际长度**（size indicated）
    - CANopenNode 的 SDO server 内部 buffer 足够大

### 本仓库当前采取的手工修改
- 文件：`G4_OTA_APP/canopen_port/OD_for_402_20260504.c`（Keil 工程编译此文件；`OD_Min_20260503.c` 已不链接，仅作历史/对照）
- **`py_scrip/OD_for_402_20260504.eds`**（PC 工具用）：每次从 CANopenEditor 再导出后，建议跑一次脚本或核对：**空的 `DefaultValue=`、`VendorNumber`/`ProductNumber` 空串**会导致 `canopen` 解析失败；**`1800:5` Event timer** 若需周期 TPDO，与固件 `PERSIST_COMM` 中一致（本仓库示例 **10 ms**）。
- 对象：`0x2010:00`（`o_2010_OTA_DataBlock`）
- 修改项：
  - `.dataLength`：**`CO_OD_2010_BUF_SIZE`**（默认 **1024**）
  - `.dataOrig`：指向静态后备缓冲区 **`s_od2010_buf[CO_OD_2010_BUF_SIZE]`**
  - `.attribute`：增加 `ODA_STR`，允许“短于最大长度”的 SDO 写入（否则会 `0x06070013`）

位置参考（搜索关键字即可）：
- `o_2010_OTA_DataBlock`
- `CO_OD_2010_BUF_SIZE`
- `s_od2010_buf`
- `ODA_STR`

### 注意事项（非常重要）
- `OD_for_402_20260504.c` 主要由工具生成；重新导出 OD 后，上述 **`0x2010`** 手工段落可能被覆盖，需重新核对。
- 覆盖后如果再次出现 PC 侧 segmented 写入中途 `SDO abort 0x06070012`（长度不匹配），优先检查 `0x2010` 的 `dataLength` 是否被恢复为较小值/0。
- 如果 `.dataOrig` 又变回 `NULL`，也可能导致 segmented/block 传输中途 abort；此时需要恢复 `s_od2010_buf` 以及 `.dataOrig = s_od2010_buf` 的改动。

### 关联配置（CANopenNode SDO server buffer）
- CANopenNode 的 SDO server segmented/block 传输还有一个**内部缓冲区大小限制**。
- 文件：`G4_OTA_APP/CANopenNode/301/CO_config.h`
- 宏：`CO_CONFIG_SDO_SRV_BUFFER_SIZE`
- 本仓库手工设置为：**1024U**
- 如果该值太小（例如默认 32），会出现：上位机 segmented 写入在约 28B 附近中途 `SDO abort 0x06070012`。

### 关联配置（SDO server timeout）
- 文件：`G4_OTA_APP/canopen_port/canopen_stage1.c`
- 宏：`SDO_SRV_TIMEOUT_TIME_MS`
- 本仓库当前（验证阶段）手工设置为：**60000U**
- 如果该值太小（例如 1000ms），PC/桥接链路偶发抖动会导致 segmented 传输中途 `SDO abort 0x05040000`（protocol timed out）。
- 说明：目前 `0x2010` 写回调会触发 SPI Flash 写入（耗时不可控），所以需要更大的超时来验证全流程。后续建议把 Flash 写入移出 OD 回调（后台任务/轮询写入），再把超时调回更合理的范围（例如 5s~10s）。

### 上位机配套要求（SDO segmented initiate 必须指示长度）
- 如果上位机在 segmented download 的 initiate 阶段**不带 size**（Byte0=0x20），CANopenNode 可能会在结束时按 `dataLength` 做一致性校验，导致 `SDO abort 0x06070013`（length too short）。
- 本仓库上位机工具 `py_scrip/ota_can_update/ota_can_update_bridge.py` 的 `sdo-write-seg` 已调整为 **Byte0=0x21 + len32le**，指示本次写入的实际长度。

### 为什么需要 `ODA_STR`
- 在 CANopenNode 的 SDO server 实现中，如果 `dataLength` 是一个“最大长度”，但 OD 条目没有设置 `ODA_STR`，当上位机用 initiate 指示了一个更短的 size（例如 64 < 1024）时，SDO server 会认为“长度太短”并直接 abort `0x06070013`。
- 给 `0x2010` 增加 `ODA_STR` 后，CANopenNode 允许写入短于 `dataLength` 的数据，并将剩余空间填 0。

### CANopen OTA 阶段 1 / 2（控制面 + 外部 Flash 管线 + 逻辑块 CRC）

**阶段 1（元数据）**

- `0x2004`：逻辑块大小（默认 512，与 `send-file` 常用切片对齐；与 `0x2010` 单次 SDO 块大小可不同）。
- `0x2005` **Caps**（位掩码）：
  - bit0：SDO `0x2010` 数据面
  - bit1：编译启用私有 CAN FD OTA（`OTA_FD_PROTOCOL_ENABLE`）
  - bit2：**阶段 2** 起为 **1** 时，固件在镜像**字节流**上按 `0x2004` 切逻辑块，要求主机在每块之后写 `0x200A` 确认（见下）。
- `0x2008`：单次 SDO 块最大长度（当前 1024），只读。

**阶段 2（`0x200A` 门禁 + 与 PC 对齐的块 CRC）**

- 固件：`od_ext_registry.c` 在会话内对**已接收字节流**按 `0x2004` 累加；每凑满一块或文件尾不足一块时，计算该切片 CRC，并置位“等待 `0x200A`”。
- 主机顺序：先 **expedited 写 `0x200A:01`**（ChunkIndex，**从 1 开始** 的 `uint16` LE），再 **expedited 写 `0x200A:02`**（ChunkCRC，`uint32` LE）。第二次写完成时固件校验；通过后才会接受后续 `0x2010`/FD 载荷。
- **块 CRC 算法**与整包 `0x2003` 在 PC 工具中的 `_crc32_stm32_hw` **相同**（poly `0x04C11DB7`，init `0xFFFFFFFF`，**非** reflected；按**原始字节流**按位计算）。注意：与 STM32 **硬件** CRC 按字填充累加整图的方式不同；**每逻辑块**在固件内用与 PC 一致的**按位**实现，避免与 HW 状态机交叉。
- 若块 CRC 或序号不对，`0x2006`：`0xE030` CRC 不符，`0xE031` 序号不符；在未挂起块时写 `0x200A`：`0xE032`；在仍等待 `0x200A` 时继续发载荷：`0xE033`；commit 时仍有未确认块：`0xE034`。**同一逻辑块**：对期望块连续错 `0x200A :02` 达到 `OTA_CHUNK_CRC_MISMATCH_MAX_RETRY`（默认 10）后 → **`0x2006=E036`**，`0x2001=3`，`0x2010`/CAN FD 与后续 `0x200A` 均拒绝；主机应 SDO 写 **`0x2000:00` 命令字节 3（abort）**，清会话后再重开。
- 过渡：若固件 **Caps 不含 bit2**（旧阶段 1 构建），PC 侧 `ota_can_update_bridge.py` 不会发 `0x200A`，行为与旧版一致。

