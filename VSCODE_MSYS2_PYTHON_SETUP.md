# Windows：VS Code、MSYS2 UCRT64 與 Python 環境安裝教程

本文件是 `WINDOWS_SETUP.md` 的前置補充，寫給第一次配置開發環境的新生。

完成後，你會得到兩套用途不同的環境：

- **MSYS2 UCRT64 終端機**：執行 `make`、燒錄與 `make monitor`。
- **Windows PowerShell + 專案 Python 環境**：安裝 Python 套件、執行地面站 GUI，以及使用 VS Code 的三角形按鈕。

> 請不要混用兩者。尤其不要讓 VS Code 把 `C:\...\python.exe` 形式的 Windows 指令送進 MSYS2 Bash，否則會出現 `command not found`。

---

## 1. 先了解要安裝什麼

| 軟體 | 用途 | 本專案中的工作 |
|---|---|---|
| Visual Studio Code | 編輯器 | 開啟專案、編輯程式、執行 Python |
| MSYS2 UCRT64 | 類似 Linux 的 Windows 終端環境 | 執行 `make`、編譯、燒錄、序列埠監測 |
| Windows Python | Windows 原生 Python | 執行地面站 GUI |
| VS Code Python 擴充套件 | 讓 VS Code 認得 Python | 選擇直譯器、使用三角形執行程式 |

MSYS2 裡的 Python 與 Windows Python 是兩個不同的 Python。即使兩者版本相同，安裝在其中一邊的套件也不會自動出現在另一邊。

---

## 2. 下載並安裝 VS Code

1. 開啟 [VS Code 官方下載頁](https://code.visualstudio.com/download)。
2. 選擇 Windows 的 **User Installer x64**。
3. 執行安裝程式。
4. 建議勾選：
   - `Add to PATH`
   - `Add "Open with Code" action`
   - 將 VS Code 設為支援檔案類型的編輯器
5. 完成安裝並開啟 VS Code。

### 安裝 Python 擴充套件

1. 點擊 VS Code 左側的「Extensions／延伸模組」圖示。
2. 搜尋 `Python`。
3. 找到發行者為 **Microsoft** 的 Python 擴充套件。
4. 按下 **Install**。

也可以從 [Microsoft Python extension](https://marketplace.visualstudio.com/items?itemName=ms-python.python) 查看官方頁面。

> Python 擴充套件不包含 Python 本身，下一節仍需安裝 Python。

---

## 3. 安裝 Windows Python

這一套 Python 專門用來執行地面站 GUI 和 VS Code 三角形按鈕。

1. 開啟 [Python Windows 官方下載頁](https://www.python.org/downloads/windows/)。
2. 下載目前穩定版的 64 位元 Windows Installer。
3. 啟動安裝程式。
4. 如果畫面提供 `Add python.exe to PATH`，請勾選。
5. 選擇 `Install Now`，等待安裝完成。
6. 關閉並重新開啟 VS Code，讓新的 PATH 生效。

### 驗證 Windows Python

在 VS Code 上方選單選擇：

1. `Terminal` → `New Terminal`
2. 確認終端機右上角顯示 **PowerShell**。
3. 輸入：

```powershell
python --version
python -m pip --version
where.exe python
```

正常情況會顯示 Python 版本、pip 版本及 `python.exe` 的實際路徑。

如果 `python` 找不到，但 `py --version` 有結果，可暫時用：

```powershell
py -m pip --version
```

若兩個指令都找不到，請重新執行 Python 安裝程式，確認已安裝 Python 並加入 PATH。

---

## 4. 安裝 MSYS2

1. 開啟 [MSYS2 官方安裝說明](https://www.msys2.org/docs/installer/)。
2. 下載官方 64 位元安裝程式。
3. 建議安裝至預設路徑：

```text
C:\msys64
```

4. 安裝完成後，從 Windows 開始功能表開啟 **MSYS2 UCRT64**。

安裝路徑請遵守以下原則：

- 使用短路徑。
- 不要有空白。
- 不要有中文或其他特殊字元。
- 不要安裝在網路磁碟。

本人的電腦若已安裝在以下位置，也可以繼續使用：

```text
D:\Applications\msys2
```

但替同學建立新環境時，建議使用官方預設的 `C:\msys64`，比較不容易填錯路徑。

---

## 5. 更新 MSYS2 並安裝基本工具

以下指令只能在 **MSYS2 UCRT64** 視窗中執行。

### 5.1 更新套件資料與系統

輸入：

```bash
pacman -Syu
```

如果更新程式要求關閉終端機：

1. 關閉所有 MSYS2 視窗。
2. 從開始功能表重新開啟 **MSYS2 UCRT64**。
3. 再執行一次：

```bash
pacman -Syu
```

重複到更新正常完成。

### 5.2 安裝本專案常用工具

```bash
pacman -S --needed make git mingw-w64-ucrt-x86_64-python mingw-w64-ucrt-x86_64-python-pip mingw-w64-ucrt-x86_64-python-pyserial
```

出現確認問題時輸入 `Y`，再按 Enter。

### 5.3 驗證目前確實是 UCRT64

```bash
echo $MSYSTEM
which make
make --version
which python3
python3 --version
python3 -c "import serial; print(serial.__version__)"
```

第一行應顯示：

```text
UCRT64
```

`which make` 與 `which python3` 應回傳實際路徑，而不是 `command not found`。

> MSYS2 官方建議一般新環境優先使用 UCRT64；它的 PATH 會包含 `/ucrt64/bin` 與 `/usr/bin`。

---

## 6. 取得並開啟專案

### 方法 A：使用 Git

在 MSYS2 UCRT64 中，先移動到預定存放位置。例如 Windows 的 `D:\isp_avionic` 在 MSYS2 中寫成 `/d/isp_avionic`：

```bash
cd /d/isp_avionic
git clone <請將這裡替換成專案的 Git 網址>
cd Iusbubula_Avionic_Board
```

### 方法 B：使用 ZIP

1. 下載專案 ZIP。
2. 解壓縮到不含中文與空白的路徑，例如：

```text
D:\isp_avionic\Iusbubula_Avionic_Board
```

### 用 VS Code 開啟正確資料夾

1. 開啟 VS Code。
2. 點選 `File` → `Open Folder`。
3. 選擇專案根目錄 `Iusbubula_Avionic_Board`。
4. 確認 VS Code 左側檔案列表可直接看見 `Makefile` 與 `WINDOWS_SETUP.md`。

如果左側只能看到 `ground_station` 裡面的檔案，代表開啟的層級太深，請重新開啟專案根目錄。

---

## 7. 在 VS Code 建立 MSYS2 UCRT64 終端機

本節會讓 VS Code 同時保留兩種終端機：

- PowerShell：作為預設終端，供 Python 三角形按鈕使用。
- MSYS2 UCRT64：由選單手動開啟，供 `make` 使用。

### 7.1 開啟 VS Code 使用者設定 JSON

1. 按 `Ctrl + Shift + P`。
2. 輸入 `Preferences: Open User Settings (JSON)`。
3. 點選該項目。

> 請編輯 **User Settings**，不要誤選 `Default Settings (JSON)`。不要刪除原有設定；若已有其他項目，要注意項目之間需用逗號分隔。

### 7.2 加入終端機設定

如果 MSYS2 安裝在官方預設的 `C:\msys64`，加入：

```json
{
    "terminal.integrated.profiles.windows": {
        "MSYS2 UCRT64": {
            "path": "C:\\msys64\\usr\\bin\\bash.exe",
            "args": ["--login", "-i"],
            "env": {
                "MSYSTEM": "UCRT64",
                "CHERE_INVOKING": "1"
            }
        }
    },
    "terminal.integrated.defaultProfile.windows": "PowerShell"
}
```

本人的 MSYS2 若在 `D:\Applications\msys2`，只將 `path` 改成：

```json
"path": "D:\\Applications\\msys2\\usr\\bin\\bash.exe"
```

各項設定的用途：

- `MSYSTEM: UCRT64`：要求 MSYS2 載入 UCRT64 環境。
- `CHERE_INVOKING: 1`：讓 Bash 保留 VS Code 目前的專案目錄。
- `defaultProfile: PowerShell`：避免 Python 三角形把 Windows Python 指令送到 Bash。

如果設定檔本來已有內容，例如：

```json
{
    "editor.fontSize": 16
}
```

加入新設定後，`"editor.fontSize": 16` 後面需要有逗號。完整結構例如：

```json
{
    "editor.fontSize": 16,
    "terminal.integrated.profiles.windows": {
        "MSYS2 UCRT64": {
            "path": "C:\\msys64\\usr\\bin\\bash.exe",
            "args": ["--login", "-i"],
            "env": {
                "MSYSTEM": "UCRT64",
                "CHERE_INVOKING": "1"
            }
        }
    },
    "terminal.integrated.defaultProfile.windows": "PowerShell"
}
```

儲存檔案後：

1. 按 `Ctrl + Shift + P`。
2. 執行 `Developer: Reload Window`。

### 7.3 開啟 MSYS2 UCRT64 終端機

1. 點選 VS Code 上方 `Terminal`。
2. 選擇 `New Terminal with Profile`。
3. 選擇 `MSYS2 UCRT64`。

也可以點擊終端區域右上角 `+` 旁的小箭頭，再選 `MSYS2 UCRT64`。

輸入以下指令驗證：

```bash
echo $MSYSTEM
pwd
which make
```

應符合以下條件：

- `echo $MSYSTEM` 顯示 `UCRT64`。
- `pwd` 顯示目前專案，例如 `/d/isp_avionic/Iusbubula_Avionic_Board`。
- `which make` 能找到 `make`。

VS Code 的終端設定方式可參考 [官方 Terminal Profiles 文件](https://code.visualstudio.com/docs/terminal/profiles)。

---

## 8. 為地面站建立專案自己的 Python 環境

本節使用 Windows Python 的 `.venv`。它會將本專案需要的 Python 套件放在專案自己的資料夾，不會污染電腦上的其他 Python 專案。

### 8.1 開啟 PowerShell

1. 點擊終端機右上角 `+` 旁的小箭頭。
2. 選擇 **PowerShell**。
3. 確認提示字元開頭是 `PS`，不是 `$`。

移動到專案根目錄：

```powershell
cd D:\isp_avionic\Iusbubula_Avionic_Board
```

### 8.2 建立 `.venv`

```powershell
python -m venv .venv
```

第一次建立可能需要一些時間。完成後，專案根目錄會出現 `.venv` 資料夾。

### 8.3 啟用 `.venv`

```powershell
.\.venv\Scripts\Activate.ps1
```

成功後，PowerShell 提示字元前方通常會顯示：

```text
(.venv)
```

若 PowerShell 顯示禁止執行指令碼，先在目前視窗執行：

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
```

再重新執行：

```powershell
.\.venv\Scripts\Activate.ps1
```

`-Scope Process` 只對目前 PowerShell 視窗生效，關閉視窗後會恢復原設定。

### 8.4 安裝地面站套件

確認提示字元前方有 `(.venv)`，然後執行：

```powershell
python -m pip install --upgrade pip
python -m pip install -r .\ground_station\gui\requirements.txt
```

使用 `python -m pip` 而不是單獨輸入 `pip`，可以確保套件安裝到目前使用的 Python。

### 8.5 驗證 Python 與套件

```powershell
python -c "import sys; print(sys.executable)"
python -m pip --version
python -m tkinter
```

第一行應指向專案內的路徑，例如：

```text
D:\isp_avionic\Iusbubula_Avionic_Board\.venv\Scripts\python.exe
```

`python -m tkinter` 若能打開一個測試視窗，代表 Tkinter GUI 功能正常。關閉測試視窗即可。

> 官方 Windows Python 通常已包含 Tkinter，不要使用 `pip install tkinter`。

---

## 9. 讓 VS Code 三角形使用正確的 Python

1. 按 `Ctrl + Shift + P`。
2. 輸入並選擇 `Python: Select Interpreter`。
3. 選擇專案中的：

```text
.venv\Scripts\python.exe
```

如果清單沒有出現：

1. 選擇 `Enter interpreter path`。
2. 選擇 `Find...`。
3. 指向：

```text
D:\isp_avionic\Iusbubula_Avionic_Board\.venv\Scripts\python.exe
```

選擇後，VS Code 視窗右下方的 Python 版本應對應 `.venv`。官方操作說明可參考 [VS Code Python environments](https://code.visualstudio.com/docs/python/environments)。

### 使用三角形執行 GUI

1. 在 VS Code 左側開啟：

```text
ground_station/gui/gui_monitor.py
```

2. 確認目前沒有 `make monitor` 或其他程式占用同一個 COM 埠。
3. 點擊編輯器右上角的三角形 **Run Python File**。
4. VS Code 應開啟 PowerShell，並用 `.venv\Scripts\python.exe` 執行該檔案。

如果三角形旁邊有多種執行方式，請選擇 Python 擴充套件提供的 **Run Python File in Terminal**，不要選 Code Runner 的執行項目。

---

## 10. 平常應如何操作

### 編譯、燒錄或開啟 monitor

開啟 **MSYS2 UCRT64** profile：

```bash
cd /d/isp_avionic/Iusbubula_Avionic_Board
make
make flash
make monitor
```

實際的 Makefile 指令與本機工具路徑，請繼續依照 `WINDOWS_SETUP.md` 配置。

### 執行地面站 GUI

開啟 **PowerShell**：

```powershell
cd D:\isp_avionic\Iusbubula_Avionic_Board
.\.venv\Scripts\Activate.ps1
cd .\ground_station
python .\gui\gui_monitor.py
```

或選好 `.venv` 直譯器後，直接在 VS Code 開啟 `gui_monitor.py` 並按右上角三角形。

> 同一個 COM 埠同一時間通常只能由一個程式開啟。要開 GUI 前，應先停止 `make monitor`；要開 monitor 前，也應先關閉 GUI。

---

## 11. Windows 路徑與 MSYS2 路徑對照

| Windows／PowerShell | MSYS2 UCRT64 |
|---|---|
| `C:\msys64` | `/c/msys64` |
| `D:\isp_avionic` | `/d/isp_avionic` |
| `D:\isp_avionic\Iusbubula_Avionic_Board` | `/d/isp_avionic/Iusbubula_Avionic_Board` |

PowerShell 使用反斜線 `\`；MSYS2 Bash 通常使用斜線 `/`。

不要在 MSYS2 Bash 中直接輸入：

```text
C:\Users\user\...\python.exe
```

Bash 可能會移除反斜線，最後變成：

```text
C:Usersuser...python.exe: command not found
```

這正是為什麼本教程保留 PowerShell 作為 VS Code 預設終端。

---

## 12. 常見問題排除

### 問題 1：按三角形後出現 `bash: C:Users...python.exe: command not found`

原因：VS Code 將 Windows Python 指令送進 MSYS2 Bash。

修復方式：

1. 確認 User Settings JSON 有：

```json
"terminal.integrated.defaultProfile.windows": "PowerShell"
```

2. 關閉 VS Code 內所有舊終端機。
3. 執行 `Developer: Reload Window`。
4. 再次確認 `Python: Select Interpreter` 選的是 `.venv\Scripts\python.exe`。
5. 重新按三角形。

### 問題 2：`python: command not found` 或「無法辨識 python」

1. 關閉並重新開啟 VS Code。
2. 在 PowerShell 執行：

```powershell
py --version
where.exe python
```

3. 如果只有 `py` 可用，可以用以下指令建立環境：

```powershell
py -m venv .venv
```

4. 若完全找不到，重新安裝 Windows Python 並加入 PATH。

### 問題 3：`No module named numpy`、`serial` 或其他模組

通常是「安裝套件的 Python」與「執行程式的 Python」不同。

在執行 GUI 的同一個 PowerShell 中檢查：

```powershell
python -c "import sys; print(sys.executable)"
python -m pip --version
python -m pip install -r .\ground_station\gui\requirements.txt
```

兩個路徑都應位於專案的 `.venv`。

### 問題 4：VS Code 找不到 MSYS2 UCRT64 profile

1. 用檔案總管確認下列檔案實際存在：

```text
C:\msys64\usr\bin\bash.exe
```

2. 若安裝在其他位置，修改設定中的 `path`。
3. 檢查 JSON 是否有紅色波浪線，尤其注意逗號與雙反斜線 `\\`。
4. 執行 `Developer: Reload Window`。

### 問題 5：終端顯示 `MSYS`，不是 `UCRT64`

確認 profile 中存在：

```json
"MSYSTEM": "UCRT64"
```

關閉舊終端後重新開啟 `MSYS2 UCRT64`，再執行：

```bash
echo $MSYSTEM
```

### 問題 6：開啟 MSYS2 後不在專案目錄

確認 profile 中存在：

```json
"CHERE_INVOKING": "1"
```

並確認 VS Code 本身是用 `File` → `Open Folder` 開啟專案根目錄。

### 問題 7：GUI 顯示無法開啟 COM5 或 `Access is denied`

COM5 可能已被以下程式占用：

- `make monitor`
- Arduino IDE Serial Monitor
- 另一個 GUI 視窗
- 尚未結束的 Python 程式

先關閉其他序列埠程式，再重新連線。不要同時用 monitor 與 GUI 讀取同一個 COM 埠。

---

## 13. 新電腦完成檢查表

逐項確認：

- [ ] VS Code 已安裝。
- [ ] Microsoft Python 擴充套件已安裝。
- [ ] PowerShell 的 `python --version` 有輸出。
- [ ] MSYS2 安裝路徑沒有中文與空白。
- [ ] MSYS2 已完成 `pacman -Syu`。
- [ ] MSYS2 UCRT64 中的 `echo $MSYSTEM` 顯示 `UCRT64`。
- [ ] MSYS2 UCRT64 中的 `make --version` 有輸出。
- [ ] VS Code 能從 profile 選單開啟 `MSYS2 UCRT64`。
- [ ] VS Code 預設終端仍是 PowerShell。
- [ ] 專案根目錄已建立 `.venv`。
- [ ] requirements 已安裝到 `.venv`。
- [ ] VS Code 已選擇 `.venv\Scripts\python.exe`。
- [ ] 按三角形會在 PowerShell 中執行 GUI。
- [ ] 開啟 GUI 前已停止其他占用 COM 埠的程式。

完成本文件後，再依照 `WINDOWS_SETUP.md` 配置 STM32 編譯器、燒錄器、Makefile、monitor 與地面站的專案操作。

---

## 官方參考資料

- [VS Code 下載](https://code.visualstudio.com/download)
- [VS Code Terminal Profiles](https://code.visualstudio.com/docs/terminal/profiles)
- [VS Code Python 教學](https://code.visualstudio.com/docs/python/python-tutorial/)
- [VS Code Python 環境選擇](https://code.visualstudio.com/docs/python/environments)
- [Python Windows 下載](https://www.python.org/downloads/windows/)
- [MSYS2 安裝說明](https://www.msys2.org/docs/installer/)
- [MSYS2 環境說明](https://www.msys2.org/docs/environments/)
