#include <windows.h>
#include <windowsx.h>
#include <mmsystem.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <string>
#include <vector>

namespace {

constexpr int kCellSize = 6;           // 每个元胞的像素边长
constexpr int kCols = 150;             // 网格列数
constexpr int kRows = 100;             // 网格行数
constexpr int kWorldWidth = kCols * kCellSize;   // 窗口像素宽
constexpr int kWorldHeight = kRows * kCellSize;  // 窗口像素高
constexpr int kChunkSize = 16;         // 分区块大小（用于局部更新优化）
constexpr int kChunkCols = (kCols + kChunkSize - 1) / kChunkSize;  // 区块列数
constexpr int kChunkRows = (kRows + kChunkSize - 1) / kChunkSize;  // 区块行数
constexpr UINT_PTR kSimulationTimer = 1;   // 定时器 ID
constexpr int kTimerIntervalMs = 8;        // 模拟步进间隔（ms）

enum class Cell : std::uint8_t {
    Empty,
    Soil,
    Water,
    Stone,
};

class Automaton {
public:
    Automaton()
        : cells_(kCols * kRows, Cell::Empty), active_(kCols * kRows, false),
          processedFrame_(kCols * kRows, 0), activeChunks_(kChunkCols * kChunkRows, false) {
        clear();
    }

    void clear() {
        // 清空所有网格状态：元胞、活跃标记、帧编号、区块标记、队列
        std::fill(cells_.begin(), cells_.end(), Cell::Empty);
        std::fill(active_.begin(), active_.end(), false);
        std::fill(processedFrame_.begin(), processedFrame_.end(), 0);
        std::fill(activeChunks_.begin(), activeChunks_.end(), false);
        activePixels_.clear();
        activeChunkQueue_.clear();
        activeCount_ = 0;
    }

    void step() {
        // 每帧翻转遍历方向，消除左右遍历偏差
        flip_ = !flip_;
        ++frameNumber_;

        // 快照本帧的活跃队列。任何被移动唤醒的像素要到下一帧才处理，
        // 这样跨区块移动的顺序是确定的。
        std::vector<int> chunksThisFrame;
        chunksThisFrame.swap(activeChunkQueue_);
        for (int chunk : chunksThisFrame) {
            activeChunks_[chunk] = false;
        }

        // 取出本帧待处理的像素列表
        std::vector<int> pixelsThisFrame;
        pixelsThisFrame.swap(activePixels_);
        // 按 y 从大到小排序，同一行根据 flip_ 左右交替
        std::sort(pixelsThisFrame.begin(), pixelsThisFrame.end(), [this](int a, int b) {
            const int ay = a / kCols;
            const int by = b / kCols;
            if (ay != by) {
                return ay > by;
            }
            return flip_ ? (a % kCols) < (b % kCols) : (a % kCols) > (b % kCols);
        });

        // 遍历所有活跃像素，根据类型调用对应的移动逻辑
        for (int cell : pixelsThisFrame) {
            if (!active_[cell]) {
                continue;  // 已被同帧其他操作取消
            }
            if (processedFrame_[cell] == frameNumber_) {
                continue;  // 本帧已处理过
            }
            active_[cell] = false;
            --activeCount_;
            processedFrame_[cell] = frameNumber_;
            const int x = cell % kCols;
            const int y = cell / kCols;
            // leftFirst 用于交替左右优先方向，避免水流单侧偏移
            const bool leftFirst = ((y & 1) == 0) == flip_;
            if (at(x, y) == Cell::Soil) {
                moveSoil(x, y, leftFirst);
            } else if (at(x, y) == Cell::Water) {
                moveWater(x, y, leftFirst);
            }
        }
    }

    void paint(int gridX, int gridY, Cell material, int radius = 2) {
        for (int y = gridY - radius; y <= gridY + radius; ++y) {
            for (int x = gridX - radius; x <= gridX + radius; ++x) {
                // 只在圆形范围内绘制
                if (!inside(x, y) || (x - gridX) * (x - gridX) + (y - gridY) * (y - gridY) > radius * radius) {
                    continue;
                }
                set(x, y, material);
                wakeAround(x, y);
            }
        }
    }

    // 读取指定位置的元胞类型，越界返回 Soil
    Cell at(int x, int y) const {
        return inside(x, y) ? cells_[index(x, y)] : Cell::Soil;
    }

    std::size_t activeCount() const {
        return activeCount_;
    }

private:
    // 判断坐标是否在网格范围内
    bool inside(int x, int y) const {
        return x >= 0 && x < kCols && y >= 0 && y < kRows;
    }

    // 将 坐标转换为一维索引
    int index(int x, int y) const {
        return y * kCols + x;
    }

    // 计算所属的区块索引
    int chunkIndex(int x, int y) const {
        return (y / kChunkSize) * kChunkCols + x / kChunkSize;
    }

    // 设置指定位置的元胞类型
    void set(int x, int y, Cell value) {
        if (inside(x, y)) {
            cells_[index(x, y)] = value;
        }
    }

    // 唤醒指定位置的像素，将其加入活跃队列
    void wake(int x, int y) {
        if (!inside(x, y) || at(x, y) == Cell::Stone) {
            return;  // 越界或石头不需要模拟
        }
        const int cell = index(x, y);
        if (!active_[cell]) {
            active_[cell] = true;
            activePixels_.push_back(cell);
            ++activeCount_;
        }
        // 标记所属区块为活跃
        const int chunk = chunkIndex(x, y);
        if (!activeChunks_[chunk]) {
            activeChunks_[chunk] = true;
            activeChunkQueue_.push_back(chunk);
        }
    }

    // 唤醒周围 3x3 范围内的像素
    void wakeAround(int x, int y) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                wake(x + dx, y + dy);
            }
        }
    }

    // 唤醒整个网格中的所有非空像素
    void wakeAll() {
        for (int y = 0; y < kRows; ++y) {
            for (int x = 0; x < kCols; ++x) {
                if (at(x, y) != Cell::Empty) {
                    wake(x, y);
                }
            }
        }
    }

    // 判断水/沙土是否可以移动到目标位置
    bool canMoveTo(int x, int y) const {
        return inside(x, y) && at(x, y) == Cell::Empty;
    }

    // 向下探测连续空格的深度，用于判断该列是否有下落空间
    int dropDepth(int x, int y) const {
        int depth = 0;
        while (inside(x, y + depth) && at(x, y + depth) == Cell::Empty) {
            ++depth;
        }
        return depth;
    }

    // 交换两个位置的元胞，并更新帧标记和唤醒邻居
    void swapCells(int fromX, int fromY, int toX, int toY) {
        std::swap(cells_[index(fromX, fromY)], cells_[index(toX, toY)]);
        processedFrame_[index(toX, toY)] = frameNumber_;
        // 目标位置可能已在本帧快照中，清除其旧标记，
        // 让 wakeAround 显式地将其排入下一帧。
        if (active_[index(toX, toY)]) {
            active_[index(toX, toY)] = false;
            --activeCount_;
        }
        wakeAround(fromX, fromY);
        wakeAround(toX, toY);
    }

    // 沙土移动逻辑：先直下，再斜下（类似沙堆物理）
    void moveSoil(int x, int y, bool leftFirst) {
        // 优先直下
        if (canMoveTo(x, y + 1)) {
            swapCells(x, y, x, y + 1);
            return;
        }
        // 正下方被挡，尝试斜下移动, leftFirst 决定先左还是先右
        const std::array<int, 2> directions = leftFirst ? std::array<int, 2>{-1, 1} : std::array<int, 2>{1, -1};
        for (int dx : directions) {
            if (canMoveTo(x + dx, y + 1)) {
                swapCells(x, y, x + dx, y + 1);
                return;
            }
        }
    }

    // 水移动逻辑：直下 -> 水平铺开 -> 斜下兜底
    // 水在空中时只走垂直下落，只有正下方被挡时才尝试水平铺开
    void moveWater(int x, int y, bool leftFirst) {
        // 正下方为空时，竖直下落
        if (canMoveTo(x, y + 1)) {
            swapCells(x, y, x, y + 1);
            return;
        }

        const std::array<int, 2> directions = leftFirst ? std::array<int, 2>{-1, 1} : std::array<int, 2>{1, -1};
        // 撞到障碍物后，先在水平方向寻找，再考虑斜下。
        // 寻找最近的一条水平路径，且该路径下方有下落空间。
        constexpr int kWaterSpreadDistance = 12;
        int outletDirection = 0;     // 找到的下落方向（-1 左 / 1 右）
        int outletDistance = kWaterSpreadDistance + 1;  // 到下落点的距离
        int widestDirection = 0;    // 水平能走到的最远方向
        int widestDistance = 0;     // 水平能走到的最远距离

        // 向左右两侧扫描，寻找有下落空间的最近位置
        for (int dx : directions) {
            for (int distance = 1; distance <= kWaterSpreadDistance; ++distance) {
                const int nx = x + dx * distance;
                if (!canMoveTo(nx, y)) {
                    break;  // 水平方向被挡，停止扫描
                }

                // 记录最远可达位置
                widestDirection = dx;
                widestDistance = distance;
                // 找到下方有空间的位置，记录最近的
                if (dropDepth(nx, y + 1) > 0 && distance < outletDistance) {
                    outletDirection = dx;
                    outletDistance = distance;
                }
            }
        }

        // 优先移动到有下落空间的位置
        if (outletDirection != 0) {
            swapCells(x, y, x + outletDirection, y);
            return;
        }
        // 没有找到下落点，但水平方向有空间，就继续水平铺开
        if (widestDistance > 0) {
            swapCells(x, y, x + widestDirection, y);
            return;
        }

        // 斜向移动是当水平方向完全被堵时才使用
        // 只要存在垂直下落空间，绝不会执行斜向移动
        for (int dx : directions) {
            if (canMoveTo(x + dx, y + 1)) {
                swapCells(x, y, x + dx, y + 1);
                return;
            }
        }
    }

    std::vector<Cell> cells_;                // 网格数据，存储所有元胞类型
    std::vector<bool> active_;               // 标记哪些像素需要模拟
    std::vector<int> activePixels_;          // 活跃像素队列
    std::vector<std::uint64_t> processedFrame_;  // 记录每个像素最后处理的帧号，防止重复处理
    std::vector<bool> activeChunks_;         // 标记哪些区块有活跃像素
    std::vector<int> activeChunkQueue_;      // 活跃区块队列
    bool flip_ = false;                      // 遍历方向翻转标记
    std::uint64_t frameNumber_ = 0;          // 当前帧编号
    std::size_t activeCount_ = 0;            // 活跃像素总数
};

Automaton g_world;                   // 模拟世界实例
Cell g_selected = Cell::Soil;         // 当前选中的绘制材料
bool g_mouseDown = false;             // 鼠标左键是否按下
bool g_paused = false;                // 是否暂停模拟
POINT g_paintPosition{};              // 鼠标当前绘制位置
std::vector<std::uint32_t> g_frame;  // 渲染帧缓冲区
int g_framesThisSecond = 0;          // 本秒已渲染帧数
int g_fps = 0;                       // 当前 FPS
std::chrono::steady_clock::time_point g_fpsUpdateTime = std::chrono::steady_clock::now();

// 将网格状态渲染到帧缓冲区，再通过 SetDIBitsToDevice 绘制到屏幕
void drawWorld(HDC target) {
    // 填充黑色背景
    g_frame.assign(kWorldWidth * kWorldHeight, 0x00000000u);

    // 遍历每个网格单元，将其颜色写入帧缓冲区
    for (int y = 0; y < kRows; ++y) {
        for (int x = 0; x < kCols; ++x) {
            std::uint32_t color = 0x00000000u;
            switch (g_world.at(x, y)) {
            case Cell::Soil:
                color = 0x009C6930u;   // 棕色
                break;
            case Cell::Water:
                color = 0x002891DCu;   // 蓝色
                break;
            case Cell::Stone:
                color = 0x00707070u;   // 灰色
                break;
            case Cell::Empty:
                break;
            }

            if (color == 0) {
                continue;
            }
            // 将每个元胞放大为 kCellSize x kCellSize 的像素块
            for (int py = 0; py < kCellSize; ++py) {
                const int pixelY = y * kCellSize + py;
                std::fill_n(g_frame.begin() + pixelY * kWorldWidth + x * kCellSize, kCellSize, color);
            }
        }
    }

    // 配置位图信息并一次性绘制到设备上下文
    BITMAPINFO bitmapInfo{};
    bitmapInfo.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bitmapInfo.bmiHeader.biWidth = kWorldWidth;
    bitmapInfo.bmiHeader.biHeight = -kWorldHeight;  // 负值表示从上到下扫描
    bitmapInfo.bmiHeader.biPlanes = 1;
    bitmapInfo.bmiHeader.biBitCount = 32;
    bitmapInfo.bmiHeader.biCompression = BI_RGB;

    SetDIBitsToDevice(target, 0, 0, kWorldWidth, kWorldHeight, 0, 0, 0, kWorldHeight,
        g_frame.data(), &bitmapInfo, DIB_RGB_COLORS);
}

// 根据鼠标坐标在网格上绘制
void paintFromCursor(HWND window, LPARAM lParam) {
    g_paintPosition.x = GET_X_LPARAM(lParam);
    g_paintPosition.y = GET_Y_LPARAM(lParam);
    const int x = g_paintPosition.x / kCellSize;
    const int y = g_paintPosition.y / kCellSize;
    g_world.paint(x, y, g_selected, 2);
    InvalidateRect(window, nullptr, FALSE);
}

// 在鼠标按住位置持续绘制
void paintAtHeldPosition() {
    const int x = g_paintPosition.x / kCellSize;
    const int y = g_paintPosition.y / kCellSize;
    g_world.paint(x, y, g_selected, 2);
}

void drawText(HDC hdc, int x, int y, const wchar_t* text, COLORREF color) {
    SetTextColor(hdc, color);
    SetBkMode(hdc, TRANSPARENT);
    TextOutW(hdc, x, y, text, lstrlenW(text));
}

void updateFps() {
    ++g_framesThisSecond;
    const auto now = std::chrono::steady_clock::now();
    if (now - g_fpsUpdateTime >= std::chrono::seconds(1)) {
        g_fps = g_framesThisSecond;
        g_framesThisSecond = 0;
        g_fpsUpdateTime = now;
    }
}

LRESULT CALLBACK windowProc(HWND window, UINT message, WPARAM wParam, LPARAM lParam) {
    switch (message) {
    case WM_CREATE:
        // 创建窗口时初始化定时器，设置系统计时精度为 1ms
        timeBeginPeriod(1);
        SetTimer(window, kSimulationTimer, kTimerIntervalMs, nullptr);
        return 0;

    case WM_TIMER:
        if (!g_paused) {
            if (g_mouseDown) {
                paintAtHeldPosition();
            }
            g_world.step();
            updateFps();
            InvalidateRect(window, nullptr, FALSE);
        }
        return 0;

    case WM_LBUTTONDOWN:
        g_mouseDown = true;
        SetCapture(window);
        paintFromCursor(window, lParam);
        return 0;

    case WM_LBUTTONUP:
        g_mouseDown = false;
        ReleaseCapture();
        return 0;

    case WM_MOUSEMOVE:
        if (g_mouseDown) {
            paintFromCursor(window, lParam);
        }
        return 0;

    case WM_KEYDOWN:
        switch (wParam) {
        case '1':
            g_selected = Cell::Soil;
            return 0;
        case '2':
            g_selected = Cell::Water;
            return 0;
        case '3':
            g_selected = Cell::Stone;
            return 0;
        case '4':
            g_selected = Cell::Empty;
            return 0;
        case VK_SPACE:
            g_paused = !g_paused;
            return 0;
        case 'C':
            g_world.clear();
            InvalidateRect(window, nullptr, FALSE);
            return 0;
        }
        break;

    case WM_PAINT: {
        PAINTSTRUCT paint{};
        RECT client{};
        GetClientRect(window, &client);
        HDC windowDc = BeginPaint(window, &paint);

        // 将整个客户区先绘制到离屏缓冲区，再一次性复制到屏幕
        HDC bufferDc = CreateCompatibleDC(windowDc);
        HBITMAP bufferBitmap = CreateCompatibleBitmap(windowDc,
            client.right - client.left, client.bottom - client.top);
        HGDIOBJ oldBitmap = SelectObject(bufferDc, bufferBitmap);
        FillRect(bufferDc, &client, static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH)));
        drawWorld(bufferDc);

        // 绘制 FPS 和活跃像素数
        wchar_t fpsText[32]{};
        std::wstring fpsLabel = L"FPS: " + std::to_wstring(g_fps);
        drawText(bufferDc, 10, 8, fpsLabel.c_str(), RGB(235, 235, 235));

        std::wstring activeLabel = L"Active: " + std::to_wstring(g_world.activeCount());
        drawText(bufferDc, 10, 30, activeLabel.c_str(), RGB(145, 220, 145));

        const int infoY = kWorldHeight + 10;
        drawText(bufferDc, 12, infoY, L"1: Soil   2: Water   3: Stone   4: Eraser   Space: Pause   C: Reset", RGB(185, 185, 185));
        const wchar_t* selectedText = L"Selected: Soil";
        COLORREF selectedColor = RGB(187, 143, 61);
        if (g_selected == Cell::Water) {
            selectedText = L"Selected: Water";
            selectedColor = RGB(70, 164, 231);
        } else if (g_selected == Cell::Stone) {
            selectedText = L"Selected: Stone";
            selectedColor = RGB(175, 175, 175);
        } else if (g_selected == Cell::Empty) {
            selectedText = L"Selected: Eraser";
            selectedColor = RGB(235, 105, 105);
        }
        drawText(bufferDc, 12, infoY + 22, selectedText, selectedColor);
        if (g_paused) {
            drawText(bufferDc, 220, infoY + 22, L"PAUSED", RGB(235, 195, 75));
        }

        // 将缓冲区一次性复制到屏幕
        BitBlt(windowDc, 0, 0, client.right, client.bottom, bufferDc, 0, 0, SRCCOPY);
        SelectObject(bufferDc, oldBitmap);
        DeleteObject(bufferBitmap);
        DeleteDC(bufferDc);
        EndPaint(window, &paint);
        return 0;
    }

    case WM_ERASEBKGND:
        return 1;

    case WM_DESTROY:
        KillTimer(window, kSimulationTimer);
        timeEndPeriod(1);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(window, message, wParam, lParam);
}

} // namespace

int APIENTRY wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int showCommand) {
    const wchar_t kClassName[] = L"SoilWaterAutomatonWindow";

    WNDCLASSW windowClass{};
    windowClass.hInstance = instance;
    windowClass.lpszClassName = kClassName;
    windowClass.lpfnWndProc = windowProc;
    windowClass.hCursor = LoadCursor(nullptr, IDC_CROSS);  // 十字光标，方便精准绘制
    windowClass.hbrBackground = nullptr;  // 不使用默认背景（WM_PAINT 自行绘制）

    if (!RegisterClassW(&windowClass)) {
        return 1;
    }

    const DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT windowRect{0, 0, kWorldWidth, kWorldHeight + 60};  // +60 预留给底部信息栏
    AdjustWindowRect(&windowRect, style, FALSE);

    HWND window = CreateWindowExW(0, kClassName, L"Soil / Water Cellular Automaton",
        style, CW_USEDEFAULT, CW_USEDEFAULT, windowRect.right - windowRect.left,
        windowRect.bottom - windowRect.top, nullptr, nullptr, instance, nullptr);
    if (!window) {
        return 1;
    }

    ShowWindow(window, showCommand);
    UpdateWindow(window);

    MSG message{};
    while (GetMessageW(&message, nullptr, 0, 0) > 0) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return static_cast<int>(message.wParam);
}
