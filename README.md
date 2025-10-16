# UniLidar ROS 2 (Foxy) — Clean Workspace

只保留 **ROS 2 (ament)** 的 UniLidar 驅動/節點（`unitree_lidar_ros2`）。
此工作空間不含任何 ROS1/catkin 內容，也不附帶廠商 SDK 的二進位檔。

> **重點**：本專案依賴 **UniLidar SDK（含 `include/` 與 `lib/`）**。
> 請自行從原廠取得對應平台的 SDK（x86_64 / aarch64），並在建置前設定環境變數 `UNILIDAR_SDK_DIR` 指向 SDK 根目錄。

---

## 專案結構

```
unilidar_ros2_foxy_ws/
├─ src/
│  └─ unitree_lidar_ros2/     # ROS 2 節點與相關程式碼
├─ .gitignore
└─ README.md   ← 你正在看的文件
```

> 這個 repo 本身就是一個 **ROS 2 Foxy 工作空間**；請在此目錄下直接使用 `colcon build`。

---

## 支援環境

* Ubuntu 20.04（Focal）
* **ROS 2 Foxy**（rclcpp、ament_cmake）
* CMake >= 3.16，GCC/G++ >= 9
* 可選：PCL（如 SDK 需要）

> Jetson Orin（aarch64）請使用 **Foxy** 與 **ARM64 版** UniLidar SDK。

---

## 事前準備

1. 安裝 ROS 2 Foxy 與基本工具（略）
2. 安裝 rosdep / colcon 等：

   ```bash
   sudo apt update
   sudo apt install -y python3-colcon-common-extensions python3-rosdep
   sudo rosdep init 2>/dev/null || true
   rosdep update
   ```

---

## 安裝 UniLidar SDK（重要）

1. 取得對應平台的 **UniLidar SDK** 壓縮包或安裝包。
2. 放置成如下結構（範例）：

   ```
   ~/unilidar_sdk/unitree_lidar_sdk/
     ├─ include/                    # e.g. unitree_lidar_sdk_pcl.h 等
     └─ lib/                        # e.g. libunitree_lidar_sdk_pcl.so（或其他實際名稱）
   ```
3. 設定環境變數（建議寫入 `~/.bashrc`）：

   ```bash
   export UNILIDAR_SDK_DIR=~/unilidar_sdk/unitree_lidar_sdk
   export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$UNILIDAR_SDK_DIR/lib
   ```

> **如何確認 SDK 完整？**
>
> * 標頭：`ls $UNILIDAR_SDK_DIR/include | grep unitree_lidar_sdk_pcl.h`
> * 函式庫：`ls $UNILIDAR_SDK_DIR/lib/lib*.so`

---

## 建置（Build）

在工作空間根目錄（本 repo 根目錄）執行：

```bash
# 安裝相依
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 建置（加入 rpath 與 SDK lib 搜尋路徑，確保連結與執行時能找到 .so）
colcon build --cmake-args \
  -DCMAKE_CXX_STANDARD=14 -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,-rpath,$UNILIDAR_SDK_DIR/lib -L$UNILIDAR_SDK_DIR/lib"
```

建置完成後：

```bash
source install/setup.bash
```

> 若仍出現 `cannot find -lunitree_lidar_sdk(_pcl)`：
>
> * 請檢查 `$UNILIDAR_SDK_DIR/lib` 內實際 `.so` 名稱，例如 `libunitree_lidar_sdk_pcl.so`，必要時在 `--cmake-args` 加上 `-l<實際名稱>`（`libXXX.so` 寫成 `-lXXX`）。
> * 確認 `LD_LIBRARY_PATH` 已包含 `$UNILIDAR_SDK_DIR/lib`。

---

## 執行（Run）

常見的執行方式（名稱以此專案慣例示意）：

```bash
# 查看可執行檔名稱
ros2 pkg executables unitree_lidar_ros2

# 例：啟動節點（依實際可執行檔名為準，常見為 unitree_lidar_ros2_node）
ros2 run unitree_lidar_ros2 unitree_lidar_ros2_node \
  --ros-args \
  -p frame_id:=lidar \
  -p use_pcl:=true
```

> 你也可以建立 `params.yaml` 並用 `--ros-args --params-file params.yaml` 載入。
> 可用 `ros2 param list`/`ros2 param get` 查看實際參數名稱。

---

## 疑難排解

* **`fatal error: unitree_lidar_sdk_pcl.h: No such file or directory`**
  → `UNILIDAR_SDK_DIR` 未設定或 `include/` 路徑不正確。
* **`cannot find -lunitree_lidar_sdk(_pcl)`**
  → 缺少 SDK `.so` 或名字不符；請確認 `$UNILIDAR_SDK_DIR/lib/` 內存在實際 `.so` 並在建置時加入 `-L… -l…`，或加上 `-Wl,-rpath,` 方便執行期尋找。
* **Jetson Orin 連結錯誤**
  → 請確認放的是 **aarch64** 版本的 SDK `.so`，不是 x86_64。
* **PCL 相關警告（CMP0074 / PCL_ROOT）**
  → 一般為 CMake 提示，不影響功能；確保 PCL 與其 dev 套件安裝正確即可（如 `sudo apt install libpcl-dev`）。

---

## 在 Jetson Orin（Foxy / aarch64）上使用

```bash
# 設定 SDK（aarch64 版）
export UNILIDAR_SDK_DIR=~/unilidar_sdk/unitree_lidar_sdk
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$UNILIDAR_SDK_DIR/lib

# 取用並建置
git clone git@github.com:JH-chen003/unilidar_ros2_foxy.git ~/unilidar_ros2_foxy_ws
cd ~/unilidar_ros2_foxy_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args \
  -DCMAKE_CXX_STANDARD=14 -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,-rpath,$UNILIDAR_SDK_DIR/lib -L$UNILIDAR_SDK_DIR/lib"
source install/setup.bash
```

---

## 貢獻 / 版本管理

* 請勿將廠商 SDK 的二進位檔（`.so`）提交至 repo。
* 如需上傳大型檔案，建議使用 **Git LFS**。
* Issue / PR 歡迎以最小重現與環境資訊（Foxy 版本、CUDA/JetPack、SDK 版本）提供。

---

## 授權

* 此 repo 的原始碼授權依各檔頭或資料夾內 LICENSE 而定。
* UniLidar SDK 的授權條款以原廠提供為準，本 repo 不包含該 SDK 的二進位。

---

### 一鍵建立本檔（可選）

```bash
cat > README.md <<'EOF'
<把本 README 的全文貼在這裡>
EOF
