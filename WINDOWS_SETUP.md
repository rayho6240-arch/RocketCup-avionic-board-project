# Windows 環境配置紀錄

本文件記錄本專案在 Windows 上從「無法編譯」到「CubeIDE 與終端皆可成功編譯」的實際問題、原因與操作。

目前只記錄已完成的第 1 階段：成功編譯。後續成功完成燒錄、序列埠與地面站 GUI 後，再依序加入。

## 學習與驗證順序

1. 成功編譯
2. 成功燒錄
3. 成功開啟終端機序列埠
4. 成功開啟地面站 GUI

每一階段通過後才進入下一階段。

---

# 第 1 階段：成功編譯

## 1. 使用環境

已驗證環境：

```text
Windows 11
MSYS2 UCRT64
STM32CubeIDE 2.1.1
GNU Tools for STM32 14.3.rel1
```

專案位置：

```text
D:\isp_avionic\Iusbubula_Avionic_Board
```

MSYS2 中的專案位置：

```text
/d/isp_avionic/Iusbubula_Avionic_Board
```

STM32CubeIDE 外掛位置：

```text
D:\Applications\STM32cubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins
```

## 2. 強制以遠端版本覆蓋本地後，為何再次無法編譯

先前 Windows 可以編譯，是因為本地曾加入 Windows 工具路徑與 USB include path 修正。

強制使用遠端版本覆蓋本地後，這些未提交的本機修正被移除，Makefile 又恢復成偏向學長 macOS 環境的設定。

此外，專案的 `.gitignore` 忽略：

```text
Debug/
```

因此下列 CubeIDE 產生的建置檔不會進入 Git：

```text
firmware/main_flight_code/Debug/makefile
firmware/main_flight_code/Debug/objects.list
firmware/main_flight_code/Debug/**/subdir.mk
```

學長 Mac 上可能保留正確的本機 Debug 建置資料，但這些內容不會隨 Git 傳到 Windows。Windows 重新 Generate 或重新產生 Debug 建置檔後，就可能失去 USB include paths。

## 3. 第一個問題：ARM GCC 路徑格式錯誤

### 錯誤訊息

```text
/bin/sh: arm-none-eabi-gcc: command not found
Error 127
```

### 當時的錯誤設定

```make
CUBEIDE_PLUGINS ?= D:/Applications/STM32cubeIDE/STM32CubeIDE_2.1.1/STM32CubeIDE/plugins
```

頂層 Makefile 將它加入 PATH 後顯示：

```text
PATH="D:/Applications/.../tools/bin:$PATH"
```

MSYS2 的 PATH 使用冒號 `:` 分隔資料夾，因此 `D:/...` 中的磁碟機冒號可能被當成 PATH 分隔符，導致 shell 找不到 `arm-none-eabi-gcc`。

### 正確設定

MSYS2 Makefile 應使用 `/d/...` 格式：

```make
CUBEIDE_PLUGINS ?= /d/Applications/STM32cubeIDE/STM32CubeIDE_2.1.1/STM32CubeIDE/plugins

GCC_PATH := $(CUBEIDE_PLUGINS)/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin

CUBEPROG := $(CUBEIDE_PLUGINS)/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.400.202601091506/tools/bin/STM32_Programmer_CLI.exe
```

### 驗證工具是否存在

在 MSYS2 UCRT64 執行：

```bash
ls /d/Applications/STM32cubeIDE/STM32CubeIDE_2.1.1/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin/arm-none-eabi-gcc.exe
```

查看版本：

```bash
/d/Applications/STM32cubeIDE/STM32CubeIDE_2.1.1/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin/arm-none-eabi-gcc.exe --version
```

### 應掌握的觀念

```text
arm-none-eabi-gcc: command not found
```

代表編譯器尚未啟動，應先檢查 `GCC_PATH` 與 `PATH`，而不是先處理原始碼或 include path。

Shell 的錯誤碼 `127` 通常表示找不到指令。

## 4. 第二個問題：USB 標頭找不到

### 錯誤訊息

```text
fatal error: usbd_core.h: No such file or directory
fatal error: usbd_ctlreq.h: No such file or directory
fatal error: usbd_ioreq.h: No such file or directory
fatal error: usbd_cdc.h: No such file or directory
```

### 標頭實際存在的位置

```text
firmware/main_flight_code/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
firmware/main_flight_code/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
```

這不是檔案被刪除，而是 GCC 的編譯參數沒有包含這些資料夾。

### 終端建置的修正

在根目錄 Makefile 的工具鏈設定後加入：

```make
# Windows/CubeIDE Generate 後可能遺漏的 USB include paths
export C_INCLUDE_PATH := $(CURDIR)/firmware/main_flight_code/Middlewares/ST/STM32_USB_Device_Library/Core/Inc:$(CURDIR)/firmware/main_flight_code/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc:$(CURDIR)/firmware/main_flight_code/USB_DEVICE/App:$(CURDIR)/firmware/main_flight_code/USB_DEVICE/Target
```

### 為什麼使用 `export`

頂層 Makefile 的編譯流程是：

```text
根目錄 Makefile
  → export C_INCLUDE_PATH
  → make -C firmware/main_flight_code/Debug all
  → arm-none-eabi-gcc
```

`export` 讓內層 make 啟動的 GCC 繼承 `C_INCLUDE_PATH`。

### 為什麼使用 `$(CURDIR)`

`$(CURDIR)` 代表目前專案根目錄，因此專案搬到其他位置時，不需要重新寫死專案的絕對路徑。

## 5. 為什麼 Makefile 的 `C_INCLUDE_PATH` 對 CubeIDE Build 無效

從終端執行：

```bash
make build
```

會先經過根目錄 Makefile，因此可以取得 `C_INCLUDE_PATH`。

CubeIDE 按下 Build 時，輸出第一行是：

```text
make -j22 all
```

CubeIDE 直接在 `firmware/main_flight_code/Debug` 執行 generated makefile，不會經過根目錄 Makefile，因此不會取得根目錄 Makefile export 的環境變數。

兩條流程不同：

```text
終端：根目錄 Makefile → Debug/makefile → GCC
IDE：Debug/makefile → GCC
```

## 6. 在 CubeIDE 正確加入 USB Include Paths

在 Project Explorer 對 `main_flight_code` 專案按右鍵：

```text
Properties
→ C/C++ Build
→ Settings
→ Tool Settings
→ MCU GCC Compiler
→ Include paths
```

確認 Configuration 是：

```text
Debug
```

加入四個路徑：

```text
../Middlewares/ST/STM32_USB_Device_Library/Core/Inc
../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
../USB_DEVICE/App
../USB_DEVICE/Target
```

也可以使用 `Workspace...` 按鈕選取資料夾。CubeIDE 可能將路徑保存為：

```text
"${workspace_loc:/${ProjName}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc}"
```

加入後依序選擇：

```text
Apply
Apply and Close
Project → Clean...
Project → Build Project
```

重新建置時，GCC 指令應出現：

```text
-I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc
-I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
-I../USB_DEVICE/App
-I../USB_DEVICE/Target
```

完成後 CubeIDE 已成功編譯。

## 7. 為什麼單純輸入 `make` 沒有編譯

只輸入：

```bash
make
```

當時只顯示：

```text
[version] FW_GIT=nogit FW_BUILD=...
```

GNU Make 在沒有明確指定預設目標時，會執行 Makefile 中第一個普通 target。

目前第一個 target 是：

```make
gen-version:
```

因此裸 `make` 等同：

```bash
make gen-version
```

Makefile 中雖然存在：

```make
default: build
```

但 `default` 對 GNU Make 不是特殊名稱，只是一個普通 target。只有執行 `make default` 才會使用它。

### 正確的終端編譯指令

```bash
make build
```

若希望未來裸 `make` 自動編譯，可在 Makefile 前段明確設定：

```make
.DEFAULT_GOAL := build
```

不建議將目前的 `all` 設為預設，因為此專案的：

```make
all: flash monitor
```

會連帶燒錄並開啟 monitor，不只是編譯。

## 8. 如何確認終端是「完整編譯成功」

不能只在 IDE 編譯後直接執行終端 make，因為終端可能沿用 IDE 已產生的 `.o`，造成假成功。

### 先清除 IDE 編譯產物

在 MSYS2 UCRT64 的專案根目錄執行：

```bash
cd /d/isp_avionic/Iusbubula_Avionic_Board
make -C firmware/main_flight_code/Debug clean
```

### 再從終端完整編譯

```bash
make build
```

### 成功判斷

輸出應包含：

```text
Finished building target: Main_AV_F407.elf
```

確認 make 回傳值：

```bash
echo $?
```

成功必須是：

```text
0
```

確認 ELF 存在：

```bash
ls -lh firmware/main_flight_code/Debug/Main_AV_F407.elf
```

以下條件同時成立，才算終端編譯通關：

- 已先 Clean，沒有沿用 IDE 的舊 `.o`
- `make build` 回傳 0
- 顯示 `Finished building target`
- `Main_AV_F407.elf` 存在且時間為本次編譯時間

## 9. `FW_GIT=nogit` 的意義

```text
[version] FW_GIT=nogit
```

表示 Makefile 在目前 MSYS2 環境中沒有成功取得 `git describe` 的輸出。

這不是 C/C++ 編譯錯誤，也不會阻止 ELF 產生。它只影響韌體開機橫幅中的 Git 版本資訊。

## 10. 第 1 階段通關結果

目前已完成：

- CubeIDE 可以成功編譯
- MSYS2 終端可以在 Clean 後完整編譯
- ARM GCC 路徑已使用 MSYS2 `/d/...` 格式
- USB Core、CDC、USB_DEVICE include paths 已補齊
- 已理解 IDE 與根目錄 Makefile 是不同的建置入口
- 已理解裸 `make` 為何只執行 `gen-version`
- 已成功產生 `Main_AV_F407.elf`

下一階段：成功燒錄。

---

# 第 3 階段：成功開啟終端機序列埠

第 2 階段 `make flash` 已實際成功；詳細燒錄紀錄之後另行補充。本節記錄 Windows 開啟序列 monitor 時遇到的問題與必要修改。

## 1. 確認韌體 UART 設定

USART2 的 baud rate 由韌體設定：

```c
huart2.Init.BaudRate = 460800;
```

因此這個版本的 monitor 必須使用：

```text
Port: COM5
Baud: 460800
Data bits: 8
Parity: None
Stop bits: 1
```

baud rate 必須以目前原始碼為準，不能直接套用其他分支或舊版本的 115200。

## 2. 確認 Windows 序列埠

列出 Windows 可用序列埠：

```bash
/d/Applications/msys2/ucrt64/bin/python3.exe -m serial.tools.list_ports -v
```

實際辨識結果：

```text
COM3  Bluetooth virtual serial port
COM4  Bluetooth virtual serial port
COM5  USB-SERIAL CH340
```

所以航電 USB-TTL 應使用：

```text
COM5
```

## 3. UART 實體接線

| STM32 航電板 | CH340 USB-TTL |
|---|---|
| USART2 TX | RX |
| USART2 RX | TX |
| GND | GND |

注意事項：

- TX 與 RX 必須交叉連接。
- STM32 與 CH340 必須共地。
- STM32 使用 3.3 V 邏輯。
- 如果只讀取輸出，至少需要 `STM32 TX → CH340 RX` 與共地。
- Arduino Serial Monitor、CubeIDE Terminal、地面站 GUI 與 `make monitor` 不可同時占用 COM5。

## 4. 原本 `make monitor` 為何失敗

原本 Makefile 的 monitor 是 macOS 版本，只會搜尋：

```text
/dev/cu.usbserial-*
/dev/cu.SLAB_USBtoUART*
/dev/cu.wchusbserial*
/dev/cu.usbmodem*
```

在 Windows 執行時出現：

```text
[ERROR] 找不到序列埠。請插上 USB-TTL，或手動指定：make monitor PORT=/dev/cu.xxx
目前可用的 /dev/cu.* 裝置：
make: *** [Makefile:121: monitor] 錯誤 1
```

這不表示 CH340 沒有連接，而是 Windows 沒有 `/dev/cu.*` 裝置名稱。不同作業系統的命名方式為：

```text
macOS:   /dev/cu.*
Linux:   /dev/ttyUSB* 或 /dev/ttyACM*
Windows: COM5、COM6 等
```

## 5. 將 Makefile 直接改成 Windows Monitor

本專案目前只需要 Windows，不保留原本 macOS monitor。

### 修改序列設定

將：

```make
PORT      :=
BAUD      := 460800
```

替換成：

```make
PORT      ?= COM5
BAUD      ?= 460800
PYTHON    ?= /d/Applications/msys2/ucrt64/bin/python3.exe
```

使用 `?=` 代表提供預設值，同時允許從命令列覆蓋：

```bash
make monitor PORT=COM6
make monitor BAUD=115200
make monitor PORT=COM6 BAUD=115200
```

### 同步修改 `ground_station/serial_link.py`

`serial_link.py` 是完整 GUI、簡易 GUI 與其他 Python 工具共用的序列埠設定。請依「裝置管理員」看到的實際 COM 埠修改：

```python
DEFAULT_BAUD   = 460800
PREFERRED_PORT = "COM5"
```

若 USB-TTL 顯示為 COM6，則改成：

```python
PREFERRED_PORT = "COM6"
```

注意：目前版本的 `make monitor` 是直接執行 `serial.tools.miniterm`，不會讀取 `serial_link.py`。因此要讓所有工具一致，必須同時確認：

```text
Makefile PORT/BAUD       → make monitor 使用
serial_link.py           → GUI 與 Python 工具使用
```

若只想暫時更換 `make monitor` 的埠號，不需要修改檔案，可直接執行：

```bash
make monitor PORT=COM6 BAUD=460800
```

### 刪除 macOS monitor

刪除原本包含以下內容的完整 `monitor` target：

```text
/dev/cu.*
screen
Ctrl+A 再按 K
```

### 加入 Windows monitor

```make
## Windows serial monitor
monitor:
	@echo "[monitor] $(PORT) @ $(BAUD) (quit: Ctrl+])"
	$(PYTHON) -m serial.tools.miniterm "$(PORT)" "$(BAUD)"
```

Makefile recipe 的兩行命令前必須使用 Tab，不能使用普通空格。

`.PHONY` 原本已包含 `monitor`，不需要另外增加。

## 6. 確認 pyserial

執行：

```bash
/d/Applications/msys2/ucrt64/bin/python3.exe -c "import serial; print(serial.VERSION)"
```

成功應顯示類似：

```text
3.5
```

如果出現：

```text
No module named serial
```

代表目前指定的 MSYS2 Python 尚未安裝 pyserial。

若 PowerShell 中的 `python` 指向：

```text
D:\Applications\msys2\ucrt64\bin\python.exe
```

而且出現 `No module named pip`，請在 **MSYS2 UCRT64 終端**安裝 MSYS2 對應套件：

```bash
pacman -S mingw-w64-ucrt-x86_64-python-pip mingw-w64-ucrt-x86_64-python-pyserial
```

安裝後驗證 Makefile 指定的同一套 Python：

```bash
/d/Applications/msys2/ucrt64/bin/python3.exe -m serial.tools.list_ports -v
/d/Applications/msys2/ucrt64/bin/python3.exe -c "import serial; print(serial.VERSION)"
```

若實際 MSYS2 安裝位置不是 `/d/Applications/msys2`，也要同步修改 Makefile 的 `PYTHON`。

## 7. 開啟 Monitor

執行：

```bash
make monitor
```

預期顯示：

```text
[monitor] COM5 @ 460800 (quit: Ctrl+])
--- Miniterm on COM5  460800,8,N,1 ---
```

如果成功開啟但沒有資料，按一下 STM32 RESET，以捕捉開機輸出。

正常輸出應包含：

```text
[BOOT]
[RESET]
[ROLE]
```

以及週期性資料，例如：

```text
[GPS]
[MAG]
[RATE]
[IMU]
[HIGHG]
[PWR]
```

## 8. 離開 Monitor

miniterm 的離開快捷鍵：

```text
Ctrl + ]
```

也就是按住 Ctrl，再按右方括號 `]`。

如果快捷鍵無法使用，可另開 PowerShell：

```powershell
Get-Process python3,python -ErrorAction SilentlyContinue | Stop-Process -Force
```

如果外層 `make` 仍未結束：

```powershell
Get-Process make,python3,python -ErrorAction SilentlyContinue | Stop-Process -Force
```

## 9. 常見錯誤

### 顯示亂碼

baud rate 與韌體不一致。此版本應先使用：

```text
460800
```

並以 `huart2.Init.BaudRate` 的實際數值為準。

### `Access denied` 或無法開啟 COM5

COM5 已被其他程式占用。關閉：

- Arduino Serial Monitor
- Arduino Serial Plotter
- CubeIDE Terminal
- 舊的 miniterm
- 地面站 GUI
- 其他 Python serial 程式

### 開啟成功但沒有輸出

依序確認：

1. STM32 TX 是否接到 CH340 RX。
2. STM32 與 CH340 是否共地。
3. 是否選到 COM5。
4. baud 是否為 460800。
5. 按下 STM32 RESET。

## 10. 第 3 階段通關條件

以下條件全部成立才算成功：

- `make monitor` 能開啟 COM5。
- miniterm 顯示 `460800,8,N,1`。
- 按 RESET 後能看到 `[BOOT]`。
- 輸出不是亂碼。
- 可以持續看到航電資料。
- `Ctrl+]` 能正常離開。
- 離開後 COM5 不再被占用。

下一階段：成功開啟地面站 GUI。

---

---

# 第 4 階段：開啟地面站 GUI

本階段只保留兩種操作方式：

1. 在 PowerShell 使用 Python 指令。
2. 使用 VS Code 右上角三角形。

不使用 `ground_station.ps1` 或其他啟動腳本。

啟動 GUI 前必須先關閉 `make monitor`、Arduino Serial Monitor、CubeIDE Terminal 或其他占用同一 COM 埠的程式。

## 1. 方法一：在 PowerShell 啟動

### 進入專案根目錄

請依照該電腦的實際專案位置調整路徑：

```powershell
cd D:\isp_avionic\Iusbubula_Avionic_Board
```

### 確認 Windows Python

```powershell
py --version
```

這裡建議使用官方 Windows Python 與專案虛擬環境，不要使用沒有 pip 的 MSYS2 Python 執行 GUI。

如果 `py` 顯示找不到指令，請先安裝官方 Windows Python，安裝時勾選 `Add Python to PATH` 與 Python Launcher。

### 建立 GUI 專用虛擬環境

以下指令在專案根目錄的 PowerShell 執行：

```powershell
cd D:\isp_avionic\Iusbubula_Avionic_Board
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
```

### 安裝 GUI 套件

第一次使用或 requirements 更新後執行：

```powershell
.\.venv\Scripts\python.exe -m pip install -r .\ground_station\gui\requirements.txt
.\.venv\Scripts\python.exe -m pip install tkintermapview
```

`tkintermapview` 是完整 GUI 右下角 OpenStreetMap 地圖使用的套件。目前它沒有列在 `gui/requirements.txt`，所以需要額外安裝。地圖圖磚還需要網路連線；無法載入時 GUI 會退回離線相對軌跡圖。

驗證：

```powershell
.\.venv\Scripts\python.exe -c "import serial,numpy,matplotlib,tkinter,tkintermapview; print('GUI + MAP OK')"
```

成功應顯示：

```text
GUI + MAP OK
```

### 開啟簡易 GUI

```powershell
.\.venv\Scripts\python.exe .\ground_station\gui\ground_gui.py
```

也可以指定 COM 與 baud：

```powershell
.\.venv\Scripts\python.exe .\ground_station\gui\ground_gui.py --port COM5 --baud 460800
```

另一台電腦若是 COM6：

```powershell
.\.venv\Scripts\python.exe .\ground_station\gui\ground_gui.py --port COM6 --baud 460800
```

### 開啟完整 3D GUI

```powershell
.\.venv\Scripts\python.exe .\ground_station\gui\gui_monitor.py
```

之後每次從專案根目錄啟動完整 GUI，只需要最後這一行。

兩個入口：

```text
ground_gui.py   = 簡易 GUI
gui_monitor.py  = 完整 3D 地面站 GUI
```

### GUI 連線操作

1. Port 選擇 CH340 的實際 COM，例如 COM5。
2. Baud 選擇 460800。
3. 按「連接 GPS / 航電」。
4. 成功後按鈕會變成「中斷連線」。
5. 終端區與感測器資料應開始更新。

若沒有資料，按一下 STM32 RESET。

關閉 GUI 視窗即可結束程式並釋放 COM 埠。

## 2. 方法二：使用 VS Code 三角形

### 安裝 Python 擴充套件

1. 在 VS Code 按 `Ctrl + Shift + X`。
2. 搜尋 `Python`。
3. 安裝 Microsoft 發行的 Python 擴充套件。

### 將 VS Code 預設終端改成 PowerShell

1. 按 `Ctrl + Shift + P`。
2. 執行 `Terminal: Select Default Profile`。
3. 選擇 `PowerShell`。
4. 關閉所有舊 UCRT64/Bash 終端。
5. 按 `Ctrl + Shift + P`。
6. 執行 `Developer: Reload Window`。

新的終端提示符應類似：

```text
PS D:\isp_avionic\Iusbubula_Avionic_Board>
```

### 選擇 Python Interpreter

1. 按 `Ctrl + Shift + P`。
2. 執行 `Python: Select Interpreter`。
3. 選擇前面已安裝 `gui/requirements.txt` 的同一套 Windows Python。

### 按三角形執行

完整 GUI：

1. 開啟 `ground_station/gui/gui_monitor.py`。
2. 確認右下角顯示正確 Python。
3. 確認 `make monitor` 已關閉。
4. 按右上角 `Run Python File` 三角形。

簡易 GUI：

1. 開啟 `ground_station/gui/ground_gui.py`。
2. 按右上角 `Run Python File` 三角形。

`ground_station/tools/realtime_charts.py` 只是即時圖表工具，不是完整地面站 GUI。

### Bash command not found

若顯示：

```text
bash: D:Applications...python.exe: command not found
```

代表 VS Code 使用 UCRT64/Bash 執行 Windows Python 路徑。

處理方式：

1. Default Profile 改成 PowerShell。
2. 關閉所有舊 Bash 終端。
3. 執行 `Developer: Reload Window`。
4. 重新選擇 Python Interpreter。
5. 再按三角形。

## 3. 常見問題

### COM 埠無法開啟或 Access denied

關閉所有可能占用 COM 的程式：

- `make monitor`
- Arduino Serial Monitor
- Arduino Serial Plotter
- CubeIDE Terminal
- 另一個 GUI
- 其他 Python serial 程式

### GUI 顯示亂碼

確認 baud 為目前韌體使用的：

```text
460800
```

### GUI 開啟但沒有資料

確認：

1. 選到 CH340 的正確 COM。
2. Baud 為 460800。
3. STM32 TX 接到 USB-TTL RX。
4. STM32 與 USB-TTL 共地。
5. 按一下 STM32 RESET。

## 4. 第 4 階段通關條件

- PowerShell 可以執行 `python .\gui\ground_gui.py`。
- PowerShell 可以執行 `python .\gui\gui_monitor.py`。
- VS Code 三角形可以使用 PowerShell 開啟 GUI。
- GUI 能使用正確 COM 與 460800。
- 按連接後顯示「中斷連線」。
- 終端與感測器資料持續更新。
- 關閉 GUI 後 COM 埠正常釋放。
