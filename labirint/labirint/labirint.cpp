#include <SFML/Graphics.hpp>
#include <vector>
#include <queue>
#include <algorithm>
#include <random>
#include <functional>
#include <cmath>
#include <windows.h>
#include <chrono>
#include <fstream>
#include <sstream>
#include <string>

using namespace std;
using pii = pair<int, int>;

// Начальные размеры лабиринта
int ROWS = 21;
int COLS = 41;
int CELL_SIZE = 20;

// Типы клеток в лабиринте
enum Cell { WALL = '#', EMPTY = ' ', START = 'S', GOAL = 'G', PATH = '.', AGENT = 'A' };
// Направления движения: вверх, вниз, влево, вправо
const vector<pii> DIRS = { {-1,0},{1,0},{0,-1},{0,1} };

// Структура лабиринта
struct Maze {
    int r, c;  // количество строк и столбцов
    vector<string> grid;  // сетка лабиринта
    pii start, goal;  // стартовая и целевая позиции

    // Конструктор с заданными размерами
    Maze(int r_, int c_) : r(r_), c(c_) { grid.assign(r, string(c, WALL)); }
    // Конструктор по умолчанию (для загрузки из файла)
    Maze() : r(0), c(0) {}

    // Получение значения клетки (константная версия)
    char at(int i, int j) const { return grid[i][j]; }
    // Получение значения клетки (для изменения)
    char& at(int i, int j) { return grid[i][j]; }

    // Проверка, находится ли клетка в пределах лабиринта
    bool inBounds(int i, int j) const { return i >= 0 && i < r && j >= 0 && j < c; }

    // Установка стартовой и конечной позиций
    void placeStartGoal() {
        start = { 1,1 };
        goal = { r - 2,c - 2 };
        at(start.first, start.second) = START;
        at(goal.first, goal.second) = GOAL;
    }

    // Загрузка лабиринта из файла
    bool loadFromFile(const string& filename) {
        ifstream file(filename);
        if (!file.is_open()) {
            return false;
        }

        // Чтение размеров лабиринта
        file >> r >> c;

        // Пропуск символа новой строки
        file.ignore(1, '\n');

        // Чтение сетки лабиринта
        grid.resize(r);
        for (int i = 0; i < r; i++) {
            getline(file, grid[i]);
        }

        // Чтение стартовой и конечной позиций
        file >> start.first >> start.second;
        file >> goal.first >> goal.second;

        file.close();
        return true;
    }

    // Сохранение лабиринта в файл
    bool saveToFile(const string& filename, const vector<pii>& agentPath = {}, pii agentPos = { -1, -1 }) const {
        ofstream file(filename);
        if (!file.is_open()) {
            return false;
        }

        // Запись размеров лабиринта
        file << r << " " << c << endl;

        // Создание копии сетки для отображения пути и агента
        vector<string> displayGrid = grid;

        // Отметка пути агента
        for (const auto& p : agentPath) {
            if (displayGrid[p.first][p.second] == EMPTY || displayGrid[p.first][p.second] == START || displayGrid[p.first][p.second] == GOAL) {
                displayGrid[p.first][p.second] = PATH;
            }
        }

        // Отметка текущей позиции агента
        if (agentPos.first >= 0 && agentPos.second >= 0 &&
            agentPos.first < r && agentPos.second < c) {
            displayGrid[agentPos.first][agentPos.second] = AGENT;
        }

        // Запись сетки лабиринта
        for (int i = 0; i < r; i++) {
            file << displayGrid[i] << endl;
        }

        // Запись стартовой и конечной позиций
        file << start.first << " " << start.second << endl;
        file << goal.first << " " << goal.second << endl;

        file.close();
        return true;
    }
};

// Генерация лабиринта алгоритмом DFS
void generateMazeDFS(Maze& m) {
    // Заполнение всего лабиринта стенами
    for (int i = 0; i < m.r; i++) for (int j = 0; j < m.c; j++) m.at(i, j) = WALL;
    random_device rd; mt19937 rng(rd());

    // Рекурсивная функция DFS
    function<void(int, int)> dfs = [&](int i, int j) {
        m.at(i, j) = EMPTY;
        // Все возможные направления (через одну клетку)
        vector<pii> dirs = { {-2,0},{2,0},{0,-2},{0,2} };
        shuffle(dirs.begin(), dirs.end(), rng);
        for (auto d : dirs) {
            int ni = i + d.first, nj = j + d.second;
            // Проверка границ (оставляем границы стенками)
            if (ni <= 0 || nj <= 0 || ni >= m.r - 1 || nj >= m.c - 1) continue;
            if (m.at(ni, nj) == WALL) {
                // Убираем стену между текущей и следующей клеткой
                m.at(i + d.first / 2, j + d.second / 2) = EMPTY;
                dfs(ni, nj);
            }
        }
        };
    // Запуск генерации из левого верхнего угла
    dfs(1, 1);
    m.placeStartGoal();
}

// Поиск пути алгоритмом BFS
bool bfs_find(const Maze& m, pii src, pii dst, vector<pii>& out, double& time_ms) {
    auto start_time = chrono::high_resolution_clock::now();

    // Массивы для отслеживания посещенных клеток и предков
    vector<vector<int>> vis(m.r, vector<int>(m.c, 0));
    vector<vector<pii>> par(m.r, vector<pii>(m.c, { -1,-1 }));
    queue<pii> q;
    q.push(src);
    vis[src.first][src.second] = 1;

    while (!q.empty()) {
        auto [i, j] = q.front(); q.pop();
        // Если достигли цели - останавливаемся
        if (pii{ i,j } == dst) break;
        // Проверяем все соседние клетки
        for (auto d : DIRS) {
            int ni = i + d.first, nj = j + d.second;
            if (!m.inBounds(ni, nj)) continue;
            if (vis[ni][nj]) continue;
            if (m.at(ni, nj) == WALL) continue;
            vis[ni][nj] = 1;
            par[ni][nj] = { i,j };
            q.push({ ni,nj });
        }
    }

    auto end_time = chrono::high_resolution_clock::now();
    time_ms = chrono::duration<double, milli>(end_time - start_time).count();

    // Если цель не достигнута - путь не найден
    if (!vis[dst.first][dst.second]) return false;

    // Восстановление пути от цели к старту
    out.clear();
    pii cur = dst;
    while (cur != src) {
        out.push_back(cur);
        cur = par[cur.first][cur.second];
    }
    reverse(out.begin(), out.end());
    return true;
}

// Структура для узла в алгоритме A*
struct Node {
    int i, j;  // координаты
    int g;     // стоимость пути от старта
    int f;     // общая оценка стоимости (g + эвристика)
    bool operator<(const Node& o)const { return f > o.f; }  // для приоритетной очереди
};

// Эвристическая функция (манхэттенское расстояние)
int manhattan(pii a, pii b) {
    return abs(a.first - b.first) + abs(a.second - b.second);
}

// Поиск пути алгоритмом A*
bool astar_find(const Maze& m, pii src, pii dst, vector<pii>& out, double& time_ms) {
    auto start_time = chrono::high_resolution_clock::now();

    const int INF = 1e9;
    // Массив стоимостей пути от старта
    vector<vector<int>> g(m.r, vector<int>(m.c, INF));
    // Массив предков
    vector<vector<pii>> par(m.r, vector<pii>(m.c, { -1,-1 }));
    priority_queue<Node> pq;

    g[src.first][src.second] = 0;
    pq.push({ src.first, src.second, 0, manhattan(src, dst) });

    while (!pq.empty()) {
        Node cur = pq.top(); pq.pop();
        // Если достигли цели
        if (cur.i == dst.first && cur.j == dst.second) break;
        // Пропускаем устаревшие узлы
        if (cur.g != g[cur.i][cur.j]) continue;

        // Проверяем соседей
        for (auto d : DIRS) {
            int ni = cur.i + d.first, nj = cur.j + d.second;
            if (!m.inBounds(ni, nj)) continue;
            if (m.at(ni, nj) == WALL) continue;

            int ng = cur.g + 1;
            if (ng < g[ni][nj]) {
                g[ni][nj] = ng;
                par[ni][nj] = { cur.i, cur.j };
                // f = g + эвристика
                pq.push({ ni, nj, ng, ng + manhattan({ni,nj}, dst) });
            }
        }
    }

    auto end_time = chrono::high_resolution_clock::now();
    time_ms = chrono::duration<double, milli>(end_time - start_time).count();

    // Если цель не достигнута
    if (g[dst.first][dst.second] == INF) return false;

    // Восстановление пути
    out.clear();
    pii cur = dst;
    while (cur != src) {
        out.push_back(cur);
        cur = par[cur.first][cur.second];
    }
    reverse(out.begin(), out.end());
    return true;
}

// Отрисовка лабиринта в окне SFML
void drawMaze(sf::RenderWindow& w, const Maze& m, pii agent, const vector<pii>* path, int cellSize, int offsetX = 0) {
    sf::RectangleShape cell({ (float)cellSize - 1.f, (float)cellSize - 1.f });

    // Отрисовка всех клеток лабиринта
    for (int i = 0; i < m.r; i++) {
        for (int j = 0; j < m.c; j++) {
            char c = m.at(i, j);
            // Установка цвета в зависимости от типа клетки
            if (c == WALL) cell.setFillColor(sf::Color(60, 60, 60));
            else if (c == EMPTY) cell.setFillColor(sf::Color::White);
            else if (c == START) cell.setFillColor(sf::Color::Green);
            else if (c == GOAL) cell.setFillColor(sf::Color::Red);
            else if (c == PATH) cell.setFillColor(sf::Color(100, 180, 255));
            else continue;

            cell.setPosition(offsetX + j * cellSize, i * cellSize);
            w.draw(cell);
        }
    }

    // Отрисовка пути (если есть)
    if (path) {
        cell.setFillColor(sf::Color(100, 180, 255));
        for (auto& p : *path) {
            cell.setPosition(offsetX + p.second * cellSize, p.first * cellSize);
            w.draw(cell);
        }
    }

    // Отрисовка агента
    cell.setFillColor(sf::Color::Yellow);
    cell.setPosition(offsetX + agent.second * cellSize, agent.first * cellSize);
    w.draw(cell);
}

// Отрисовка меню
void drawMenu(sf::RenderWindow& window, sf::Font& font, int selectedOption, int rows, int cols,
    bool rowsConfirmed, bool colsConfirmed, bool genConfirmed, int botSpeedMs,
    int playerWins, int botWins, const wstring& saveMessage = L"", bool showSaveOption = false) {

    window.clear(sf::Color(200, 200, 255));

    // Заголовок
    sf::Text title(L"Лабиринт — игровой агент", font, 40);
    title.setFillColor(sf::Color::Red);
    title.setStyle(sf::Text::Bold);
    sf::FloatRect tb = title.getLocalBounds();
    title.setOrigin(tb.width / 2, tb.height / 2);
    title.setPosition(window.getSize().x / 2.f, 70);
    window.draw(title);

    // Список опций меню (видимые и невидимые)
    vector<pair<wstring, bool>> options;

    // Основные режимы игры
    options.push_back({ L"1 - Ручной режим", true });
    options.push_back({ L"2 - Случайный агент", true });
    options.push_back({ L"3 - BFS", true });
    options.push_back({ L"4 - A*", true });
    options.push_back({ L"5 - Игрок vs Бот", true });

    // Настройки
    wstring rowsText = L"Изменить количество строк: " + to_wstring(rows);
    if (rowsConfirmed) rowsText += L" [OK]";
    options.push_back({ rowsText, true });

    wstring colsText = L"Изменить количество столбцов: " + to_wstring(cols);
    if (colsConfirmed) colsText += L" [OK]";
    options.push_back({ colsText, true });

    wstring genText = L"Сгенерировать новый лабиринт";
    if (genConfirmed) genText += L" [OK]";
    options.push_back({ genText, true });

    wstring botDiffText = L"Сложность бота: ";
    if (botSpeedMs >= 300) botDiffText += L"Лёгкая";
    else if (botSpeedMs >= 180) botDiffText += L"Средняя";
    else botDiffText += L"Сложная";
    options.push_back({ botDiffText, true });

    // Разделитель (невидимый)
    options.push_back({ L"", false });

    // Сброс счёта
    options.push_back({ L"Сбросить счёт", true });

    // Загрузка лабиринта
    options.push_back({ L"", false });
    options.push_back({ L"Загрузить лабиринт из файла", true });

    // Сохранение лабиринта (только если нужно)
    if (showSaveOption) {
        options.push_back({ L"", false });
        options.push_back({ L"Сохранить пройденный лабиринт", true });
    }

    // Отрисовка видимых опций
    int startY = 160;
    int gap = 40;
    int visibleIndex = 0;

    for (size_t i = 0; i < options.size(); i++) {
        const auto& [text, visible] = options[i];

        if (!visible) continue;

        sf::Text opt(text, font, 28);

        // Выделение выбранной опции
        if (visibleIndex == selectedOption) {
            opt.setFillColor(sf::Color::Blue);
            // Подчеркивание для настраиваемых опций
            if (i >= 5 && i <= 8) { // Настройки
                opt.setStyle(sf::Text::Underlined);
            }
            else if (i == 10) { // Сброс счёта
                opt.setStyle(sf::Text::Underlined);
            }
            else if (i == 12) { // Загрузка лабиринта
                opt.setStyle(sf::Text::Underlined);
            }
            else if (showSaveOption && i == options.size() - 1) { // Сохранение
                opt.setStyle(sf::Text::Underlined);
            }
            else {
                opt.setStyle(sf::Text::Regular);
            }
        }
        else {
            opt.setFillColor(sf::Color::Black);
            opt.setStyle(sf::Text::Regular);
        }

        // Позиционирование текста
        sf::FloatRect b = opt.getLocalBounds();
        opt.setOrigin(b.width / 2, b.height / 2);
        opt.setPosition(window.getSize().x / 2.f, startY + visibleIndex * gap);
        window.draw(opt);

        visibleIndex++;
    }

    // Отображение счёта
    sf::Text scoreText(L"Счёт (Игрок / Бот): " + to_wstring(playerWins) + L" / " + to_wstring(botWins), font, 28);
    scoreText.setFillColor(sf::Color::Black);
    sf::FloatRect sb = scoreText.getLocalBounds();
    scoreText.setOrigin(sb.width / 2, sb.height / 2);
    scoreText.setPosition(window.getSize().x / 2.f, 750);
    window.draw(scoreText);

    // Сообщение о сохранении (если есть)
    if (!saveMessage.empty()) {
        sf::Text saveMsgText(saveMessage, font, 24);
        saveMsgText.setFillColor(sf::Color::Green);
        sf::FloatRect mb = saveMsgText.getLocalBounds();
        saveMsgText.setOrigin(mb.width / 2, mb.height / 2);
        saveMsgText.setPosition(window.getSize().x / 2.f, 800);
        window.draw(saveMsgText);
    }

    window.display();
}

// Режимы работы программы
enum class Mode { MENU, MANUAL, RANDOM, BFS, ASTAR, PLAYER_VS_BOT, SAVE_DIALOG, LOAD_DIALOG };

int main() {
    // Настройка консоли для русских символов
    SetConsoleCP(1251); SetConsoleOutputCP(1251);

    // Создание окна
    sf::RenderWindow window(sf::VideoMode(1400, 900), "Лабиринт — игровой агент (SFML)");
    window.setFramerateLimit(60);

    // Загрузка шрифта
    sf::Font font;
    if (!font.loadFromFile("DejaVuSans.ttf")) return -1;

    random_device rd; mt19937 rng(rd());

    // Виды для меню и игры
    sf::View menuView(sf::FloatRect(0.f, 0.f, (float)window.getSize().x, (float)window.getSize().y)), gameView;

    Mode mode = Mode::MENU;  // Текущий режим
    int selectedOption = 0;  // Выбранная опция в меню

    // Флаги подтверждения настроек
    bool rowsConfirmed = false, colsConfirmed = false, genConfirmed = false;
    int botSpeedMs = 180;  // Скорость бота (сложность)

    sf::Clock clock, botClock;  // Таймеры

    // Основной лабиринт
    Maze maze(ROWS, COLS);
    pii agent, bot;  // Позиции игрока и бота
    vector<pii> path, botPath;  // Пути для алгоритмов
    vector<pii> fullAgentPath;  // Полный путь агента (для сохранения)

    int playerWins = 0;  // Победы игрока
    int botWins = 0;     // Победы бота

    // Время генерации путей
    double bfs_time_ms = 0.0;
    double astar_time_ms = 0.0;

    // Переменные для сохранения/загрузки
    wstring saveMessage = L"";
    string filenameInput = "maze.txt";
    bool showSaveOption = false;  // Показывать ли опцию сохранения
    bool justFinished = false;     // Только что завершена игра

    bool mazeLoadedFromFile = false;  // Лабиринт загружен из файла

    // Главный цикл программы
    while (window.isOpen()) {
        // ===== РЕЖИМ МЕНЮ =====
        while (mode == Mode::MENU && window.isOpen()) {
            window.setView(menuView);
            sf::Event e;
            while (window.pollEvent(e)) {
                if (e.type == sf::Event::Closed) window.close();

                if (e.type == sf::Event::KeyPressed) {
                    // Подсчет количества видимых опций
                    int visibleCount = 0;
                    vector<pair<wstring, bool>> tempOptions;

                    // Основные режимы игры
                    tempOptions.push_back({ L"1 - Ручной режим", true });
                    tempOptions.push_back({ L"2 - Случайный агент", true });
                    tempOptions.push_back({ L"3 - BFS", true });
                    tempOptions.push_back({ L"4 - A*", true });
                    tempOptions.push_back({ L"5 - Игрок vs Бот", true });

                    // Настройки
                    wstring rowsTextTemp = L"Изменить количество строк: " + to_wstring(ROWS);
                    if (rowsConfirmed) rowsTextTemp += L" [OK]";
                    tempOptions.push_back({ rowsTextTemp, true });

                    wstring colsTextTemp = L"Изменить количество столбцов: " + to_wstring(COLS);
                    if (colsConfirmed) colsTextTemp += L" [OK]";
                    tempOptions.push_back({ colsTextTemp, true });

                    wstring genTextTemp = L"Сгенерировать новый лабиринт";
                    if (genConfirmed) genTextTemp += L" [OK]";
                    tempOptions.push_back({ genTextTemp, true });

                    wstring botDiffTextTemp = L"Сложность бота: ";
                    if (botSpeedMs >= 300) botDiffTextTemp += L"Лёгкая";
                    else if (botSpeedMs >= 180) botDiffTextTemp += L"Средняя";
                    else botDiffTextTemp += L"Сложная";
                    tempOptions.push_back({ botDiffTextTemp, true });

                    tempOptions.push_back({ L"", false });
                    tempOptions.push_back({ L"Сбросить счёт", true });
                    tempOptions.push_back({ L"", false });
                    tempOptions.push_back({ L"Загрузить лабиринт из файла", true });

                    if (showSaveOption) {
                        tempOptions.push_back({ L"", false });
                        tempOptions.push_back({ L"Сохранить пройденный лабиринт", true });
                    }

                    // Подсчет видимых опций
                    for (const auto& [text, visible] : tempOptions) {
                        if (visible) visibleCount++;
                    }

                    // Навигация по меню
                    if (e.key.code == sf::Keyboard::Up) {
                        selectedOption = (selectedOption - 1 + visibleCount) % visibleCount;
                    }
                    if (e.key.code == sf::Keyboard::Down) {
                        selectedOption = (selectedOption + 1) % visibleCount;
                    }

                    // Изменение настроек
                    if (e.key.code == sf::Keyboard::Left || e.key.code == sf::Keyboard::Right) {
                        int realIndex = -1;
                        int currentVisible = 0;

                        // Определение реального индекса выбранной опции
                        for (size_t i = 0; i < tempOptions.size(); i++) {
                            const auto& [text, visible] = tempOptions[i];
                            if (visible) {
                                if (currentVisible == selectedOption) {
                                    realIndex = i;
                                    break;
                                }
                                currentVisible++;
                            }
                        }

                        // Изменение количества строк
                        if (realIndex == 5 && ROWS > 5) {
                            if (e.key.code == sf::Keyboard::Left) ROWS--;
                            else ROWS++;
                            // Лабиринт требует нечетных размеров
                            if (ROWS % 2 == 0) {
                                if (e.key.code == sf::Keyboard::Left) ROWS--;
                                else ROWS++;
                            }
                            rowsConfirmed = false;
                            genConfirmed = false;
                            mazeLoadedFromFile = false;
                        }
                        // Изменение количества столбцов
                        else if (realIndex == 6 && COLS > 5) {
                            if (e.key.code == sf::Keyboard::Left) COLS--;
                            else COLS++;
                            if (COLS % 2 == 0) {
                                if (e.key.code == sf::Keyboard::Left) COLS--;
                                else COLS++;
                            }
                            colsConfirmed = false;
                            genConfirmed = false;
                            mazeLoadedFromFile = false;
                        }
                        // Изменение сложности бота
                        else if (realIndex == 8) {
                            if (e.key.code == sf::Keyboard::Left) {
                                if (botSpeedMs == 300) botSpeedMs = 100;
                                else if (botSpeedMs == 180) botSpeedMs = 300;
                                else if (botSpeedMs == 100) botSpeedMs = 180;
                            }
                            if (e.key.code == sf::Keyboard::Right) {
                                if (botSpeedMs == 300) botSpeedMs = 180;
                                else if (botSpeedMs == 180) botSpeedMs = 100;
                                else if (botSpeedMs == 100) botSpeedMs = 300;
                            }
                        }
                    }

                    // Выбор опции (Enter)
                    if (e.key.code == sf::Keyboard::Enter) {
                        int realIndex = -1;
                        int currentVisible = 0;
                        vector<pair<wstring, bool>> tempOptionsForEnter;

                        // Создание списка опций для определения индекса
                        tempOptionsForEnter.push_back({ L"1 - Ручной режим", true });
                        tempOptionsForEnter.push_back({ L"2 - Случайный агент", true });
                        tempOptionsForEnter.push_back({ L"3 - BFS", true });
                        tempOptionsForEnter.push_back({ L"4 - A*", true });
                        tempOptionsForEnter.push_back({ L"5 - Игрок vs Бот", true });

                        wstring rowsTextEnter = L"Изменить количество строк: " + to_wstring(ROWS);
                        if (rowsConfirmed) rowsTextEnter += L" [OK]";
                        tempOptionsForEnter.push_back({ rowsTextEnter, true });

                        wstring colsTextEnter = L"Изменить количество столбцов: " + to_wstring(COLS);
                        if (colsConfirmed) colsTextEnter += L" [OK]";
                        tempOptionsForEnter.push_back({ colsTextEnter, true });

                        wstring genTextEnter = L"Сгенерировать новый лабиринт";
                        if (genConfirmed) genTextEnter += L" [OK]";
                        tempOptionsForEnter.push_back({ genTextEnter, true });

                        wstring botDiffTextEnter = L"Сложность бота: ";
                        if (botSpeedMs >= 300) botDiffTextEnter += L"Лёгкая";
                        else if (botSpeedMs >= 180) botDiffTextEnter += L"Средняя";
                        else botDiffTextEnter += L"Сложная";
                        tempOptionsForEnter.push_back({ botDiffTextEnter, true });

                        tempOptionsForEnter.push_back({ L"", false });
                        tempOptionsForEnter.push_back({ L"Сбросить счёт", true });
                        tempOptionsForEnter.push_back({ L"", false });
                        tempOptionsForEnter.push_back({ L"Загрузить лабиринт из файла", true });

                        if (showSaveOption) {
                            tempOptionsForEnter.push_back({ L"", false });
                            tempOptionsForEnter.push_back({ L"Сохранить пройденный лабиринт", true });
                        }

                        // Определение реального индекса
                        for (size_t i = 0; i < tempOptionsForEnter.size(); i++) {
                            const auto& [text, visible] = tempOptionsForEnter[i];
                            if (visible) {
                                if (currentVisible == selectedOption) {
                                    realIndex = i;
                                    break;
                                }
                                currentVisible++;
                            }
                        }

                        // Обработка выбора опции
                        if (realIndex == 5) { // Подтверждение строк
                            rowsConfirmed = true;
                            mazeLoadedFromFile = false;
                        }
                        else if (realIndex == 6) { // Подтверждение столбцов
                            colsConfirmed = true;
                            mazeLoadedFromFile = false;
                        }
                        else if (realIndex == 7) { // Генерация нового лабиринта
                            maze = Maze(ROWS, COLS);
                            generateMazeDFS(maze);
                            agent = maze.start;
                            bot = maze.start;
                            path.clear();
                            botPath.clear();
                            fullAgentPath.clear();
                            genConfirmed = true;
                            mazeLoadedFromFile = false;
                        }
                        else if (realIndex == 10) { // Сброс счёта
                            playerWins = 0;
                            botWins = 0;
                            saveMessage = L"Счёт сброшен!";
                        }
                        else if (realIndex == 12) { // Загрузка лабиринта
                            mode = Mode::LOAD_DIALOG;
                            break;
                        }
                        else if (showSaveOption && realIndex == tempOptionsForEnter.size() - 1) { // Сохранение
                            mode = Mode::SAVE_DIALOG;
                            break;
                        }
                        else if (realIndex >= 0 && realIndex <= 4) { // Режимы игры
                            // Если лабиринт не загружен - создаем новый
                            if (!mazeLoadedFromFile) {
                                maze = Maze(ROWS, COLS);
                                generateMazeDFS(maze);
                            }

                            // Используем актуальные размеры
                            int currentRows = mazeLoadedFromFile ? maze.r : ROWS;
                            int currentCols = mazeLoadedFromFile ? maze.c : COLS;

                            // Вычисление размера клетки
                            CELL_SIZE = min((int)window.getSize().y / currentRows, (int)window.getSize().x / 2 / currentCols);

                            // Сброс позиций и путей
                            agent = maze.start;
                            bot = maze.start;
                            path.clear();
                            botPath.clear();
                            fullAgentPath.clear();
                            fullAgentPath.push_back(maze.start);

                            // Выбор режима игры
                            switch (realIndex) {
                            case 0: mode = Mode::MANUAL; break;
                            case 1: mode = Mode::RANDOM; break;
                            case 2:
                                // Поиск пути BFS
                                if (mazeLoadedFromFile) {
                                    bfs_find(maze, agent, maze.goal, path, bfs_time_ms);
                                }
                                else {
                                    bfs_find(maze, agent, maze.goal, path, bfs_time_ms);
                                }
                                mode = Mode::BFS;
                                break;
                            case 3:
                                // Поиск пути A*
                                if (mazeLoadedFromFile) {
                                    astar_find(maze, agent, maze.goal, path, astar_time_ms);
                                }
                                else {
                                    astar_find(maze, agent, maze.goal, path, astar_time_ms);
                                }
                                mode = Mode::ASTAR;
                                break;
                            case 4:
                                mode = Mode::PLAYER_VS_BOT;
                                double dummy_time;
                                bfs_find(maze, bot, maze.goal, botPath, dummy_time);
                                botClock.restart();
                                break;
                            }

                            // Настройка игрового вида
                            gameView = sf::View(sf::FloatRect(0.f, 0.f, (float)window.getSize().x, (float)window.getSize().y));
                            window.setView(gameView);
                            showSaveOption = false;
                            justFinished = false;
                            saveMessage = L"";
                        }
                    }
                }
            }

            // Отрисовка меню
            if (mode == Mode::MENU) {
                drawMenu(window, font, selectedOption, ROWS, COLS, rowsConfirmed, colsConfirmed,
                    genConfirmed, botSpeedMs, playerWins, botWins, saveMessage, showSaveOption);
            }
        }

        // ===== ДИАЛОГ ЗАГРУЗКИ =====
        while (mode == Mode::LOAD_DIALOG && window.isOpen()) {
            window.setView(menuView);
            sf::Event e;
            while (window.pollEvent(e)) {
                if (e.type == sf::Event::Closed) window.close();
                if (e.type == sf::Event::KeyPressed) {
                    if (e.key.code == sf::Keyboard::Escape) {
                        mode = Mode::MENU;
                        break;
                    }
                    else if (e.key.code == sf::Keyboard::Enter) {
                        // Загрузка лабиринта
                        Maze loadedMaze;
                        if (loadedMaze.loadFromFile(filenameInput)) {
                            maze = loadedMaze;
                            mazeLoadedFromFile = true;
                            ROWS = maze.r;
                            COLS = maze.c;
                            saveMessage = L"Лабиринт загружен из файла: " + sf::String(filenameInput).toWideString();

                            // Поиск старта и цели в загруженном лабиринте
                            bool startFound = false, goalFound = false;
                            for (int i = 0; i < maze.r; i++) {
                                for (int j = 0; j < maze.c; j++) {
                                    if (maze.at(i, j) == START) {
                                        maze.start = { i, j };
                                        startFound = true;
                                    }
                                    else if (maze.at(i, j) == GOAL) {
                                        maze.goal = { i, j };
                                        goalFound = true;
                                    }
                                }
                            }

                            // Если не найдены - установка по умолчанию
                            if (!startFound) {
                                maze.start = { 1, 1 };
                                maze.at(maze.start.first, maze.start.second) = START;
                            }
                            if (!goalFound) {
                                maze.goal = { maze.r - 2, maze.c - 2 };
                                maze.at(maze.goal.first, maze.goal.second) = GOAL;
                            }
                        }
                        else {
                            saveMessage = L"Ошибка загрузки файла!";
                            mazeLoadedFromFile = false;
                        }
                        mode = Mode::MENU;
                        selectedOption = 12;
                        break;
                    }
                    else if (e.key.code == sf::Keyboard::BackSpace) {
                        if (!filenameInput.empty()) {
                            filenameInput.pop_back();
                        }
                    }
                }

                // Ввод имени файла
                if (e.type == sf::Event::TextEntered) {
                    if (e.text.unicode < 128 && e.text.unicode != 13 && e.text.unicode != 8) {
                        filenameInput += static_cast<char>(e.text.unicode);
                    }
                }
            }

            // Отрисовка диалога загрузки
            if (mode == Mode::LOAD_DIALOG) {
                window.clear(sf::Color(200, 200, 255));

                sf::Text title(L"Загрузка лабиринта", font, 40);
                title.setFillColor(sf::Color::Red);
                title.setStyle(sf::Text::Bold);
                sf::FloatRect tb = title.getLocalBounds();
                title.setOrigin(tb.width / 2, tb.height / 2);
                title.setPosition(window.getSize().x / 2.f, 150);
                window.draw(title);

                sf::Text prompt(L"Введите имя файла:", font, 30);
                prompt.setFillColor(sf::Color::Black);
                sf::FloatRect pb = prompt.getLocalBounds();
                prompt.setOrigin(pb.width / 2, pb.height / 2);
                prompt.setPosition(window.getSize().x / 2.f, 250);
                window.draw(prompt);

                sf::Text filenameText(sf::String(filenameInput) + L"_", font, 30);
                filenameText.setFillColor(sf::Color::Blue);
                sf::FloatRect fb = filenameText.getLocalBounds();
                filenameText.setOrigin(fb.width / 2, fb.height / 2);
                filenameText.setPosition(window.getSize().x / 2.f, 300);
                window.draw(filenameText);

                sf::Text hint1(L"Нажмите Enter для загрузки", font, 25);
                hint1.setFillColor(sf::Color::Black);
                sf::FloatRect h1b = hint1.getLocalBounds();
                hint1.setOrigin(h1b.width / 2, h1b.height / 2);
                hint1.setPosition(window.getSize().x / 2.f, 400);
                window.draw(hint1);

                sf::Text hint2(L"Нажмите Esc для отмены", font, 25);
                hint2.setFillColor(sf::Color::Black);
                sf::FloatRect h2b = hint2.getLocalBounds();
                hint2.setOrigin(h2b.width / 2, h2b.height / 2);
                hint2.setPosition(window.getSize().x / 2.f, 450);
                window.draw(hint2);

                window.display();
            }
        }

        // ===== ДИАЛОГ СОХРАНЕНИЯ =====
        while (mode == Mode::SAVE_DIALOG && window.isOpen()) {
            window.setView(menuView);
            sf::Event e;
            while (window.pollEvent(e)) {
                if (e.type == sf::Event::Closed) window.close();
                if (e.type == sf::Event::KeyPressed) {
                    if (e.key.code == sf::Keyboard::Escape) {
                        mode = Mode::MENU;
                        break;
                    }
                    else if (e.key.code == sf::Keyboard::Enter) {
                        // Сохранение лабиринта
                        if (maze.saveToFile(filenameInput, fullAgentPath, agent)) {
                            saveMessage = L"Лабиринт сохранен в файл: " + sf::String(filenameInput).toWideString();
                        }
                        else {
                            saveMessage = L"Ошибка сохранения файла!";
                        }
                        mode = Mode::MENU;
                        showSaveOption = true;
                        // Выбор опции сохранения
                        int visibleCount = 11;
                        if (showSaveOption) visibleCount += 1;
                        selectedOption = visibleCount - 1;
                        break;
                    }
                    else if (e.key.code == sf::Keyboard::BackSpace) {
                        if (!filenameInput.empty()) {
                            filenameInput.pop_back();
                        }
                    }
                }

                // Ввод имени файла
                if (e.type == sf::Event::TextEntered) {
                    if (e.text.unicode < 128 && e.text.unicode != 13 && e.text.unicode != 8) {
                        filenameInput += static_cast<char>(e.text.unicode);
                    }
                }
            }

            // Отрисовка диалога сохранения
            if (mode == Mode::SAVE_DIALOG) {
                window.clear(sf::Color(200, 200, 255));

                sf::Text title(L"Сохранение лабиринта", font, 40);
                title.setFillColor(sf::Color::Red);
                title.setStyle(sf::Text::Bold);
                sf::FloatRect tb = title.getLocalBounds();
                title.setOrigin(tb.width / 2, tb.height / 2);
                title.setPosition(window.getSize().x / 2.f, 150);
                window.draw(title);

                sf::Text prompt(L"Введите имя файла:", font, 30);
                prompt.setFillColor(sf::Color::Black);
                sf::FloatRect pb = prompt.getLocalBounds();
                prompt.setOrigin(pb.width / 2, pb.height / 2);
                prompt.setPosition(window.getSize().x / 2.f, 250);
                window.draw(prompt);

                sf::Text filenameText(sf::String(filenameInput) + L"_", font, 30);
                filenameText.setFillColor(sf::Color::Blue);
                sf::FloatRect fb = filenameText.getLocalBounds();
                filenameText.setOrigin(fb.width / 2, fb.height / 2);
                filenameText.setPosition(window.getSize().x / 2.f, 300);
                window.draw(filenameText);

                sf::Text hint1(L"Нажмите Enter для сохранения", font, 25);
                hint1.setFillColor(sf::Color::Black);
                sf::FloatRect h1b = hint1.getLocalBounds();
                hint1.setOrigin(h1b.width / 2, h1b.height / 2);
                hint1.setPosition(window.getSize().x / 2.f, 400);
                window.draw(hint1);

                sf::Text hint2(L"Нажмите Esc для отмены", font, 25);
                hint2.setFillColor(sf::Color::Black);
                sf::FloatRect h2b = hint2.getLocalBounds();
                hint2.setOrigin(h2b.width / 2, h2b.height / 2);
                hint2.setPosition(window.getSize().x / 2.f, 450);
                window.draw(hint2);

                window.display();
            }
        }

        // ===== ИГРОВЫЕ РЕЖИМЫ =====
        while (mode != Mode::MENU && mode != Mode::SAVE_DIALOG && mode != Mode::LOAD_DIALOG && window.isOpen()) {
            window.setView(gameView);
            sf::Event e;
            while (window.pollEvent(e)) if (e.type == sf::Event::Closed) window.close();

            // Подсказка о возврате в меню
            sf::Text escText(L"Esc — меню", font, 20);
            escText.setFillColor(sf::Color::Black);
            sf::FloatRect textBounds = escText.getLocalBounds();
            escText.setPosition(window.getSize().x - textBounds.width - 10,
                window.getSize().y - textBounds.height - 10);

            // Текст времени генерации пути
            sf::Text timeText(L"", font, 20);
            timeText.setFillColor(sf::Color::Black);

            if (mode == Mode::BFS) {
                wstring timeStr = L"Время генерации пути (BFS): " + to_wstring(bfs_time_ms) + L" мс";
                timeText.setString(timeStr);
            }
            else if (mode == Mode::ASTAR) {
                wstring timeStr = L"Время генерации пути (A*): " + to_wstring(astar_time_ms) + L" мс";
                timeText.setString(timeStr);
            }

            if (mode == Mode::BFS || mode == Mode::ASTAR) {
                timeText.setPosition(10.f, window.getSize().y - timeText.getLocalBounds().height - 10);
            }

            pii next = agent;

            // Возврат в меню по Esc
            if (sf::Keyboard::isKeyPressed(sf::Keyboard::Escape)) {
                mode = Mode::MENU;
                showSaveOption = justFinished;
                selectedOption = 0;
                break;
            }

            bool moved = false;

            // Ручное управление
            if (mode == Mode::MANUAL) {
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::W) && clock.getElapsedTime().asMilliseconds() > 100) {
                    next.first--;
                    moved = true;
                }
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::S) && clock.getElapsedTime().asMilliseconds() > 100) {
                    next.first++;
                    moved = true;
                }
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::A) && clock.getElapsedTime().asMilliseconds() > 100) {
                    next.second--;
                    moved = true;
                }
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::D) && clock.getElapsedTime().asMilliseconds() > 100) {
                    next.second++;
                    moved = true;
                }
                if (moved) {
                    clock.restart();
                }
            }
            // Случайный агент
            else if (mode == Mode::RANDOM && clock.getElapsedTime().asMilliseconds() > 500) {
                vector<pii> moves;
                for (auto d : DIRS) {
                    int ni = agent.first + d.first, nj = agent.second + d.second;
                    if (maze.inBounds(ni, nj) && maze.at(ni, nj) != WALL) moves.push_back({ ni, nj });
                }
                if (!moves.empty()) {
                    uniform_int_distribution<int> dist(0, moves.size() - 1);
                    next = moves[dist(rng)];
                }
                clock.restart();
            }
            // Алгоритмические режимы (BFS, A*)
            else if ((mode == Mode::BFS || mode == Mode::ASTAR) && clock.getElapsedTime().asMilliseconds() > 200) {
                if (!path.empty()) {
                    next = path.front();
                    path.erase(path.begin());
                }
                clock.restart();
            }
            // Режим "Игрок vs Бот"
            else if (mode == Mode::PLAYER_VS_BOT) {
                // Управление игроком
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::W) && clock.getElapsedTime().asMilliseconds() > 50) {
                    next.first--;
                    clock.restart();
                }
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::S) && clock.getElapsedTime().asMilliseconds() > 50) {
                    next.first++;
                    clock.restart();
                }
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::A) && clock.getElapsedTime().asMilliseconds() > 50) {
                    next.second--;
                    clock.restart();
                }
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::D) && clock.getElapsedTime().asMilliseconds() > 50) {
                    next.second++;
                    clock.restart();
                }

                // Движение бота
                if (botClock.getElapsedTime().asMilliseconds() > botSpeedMs) {
                    if (!botPath.empty()) {
                        bot = botPath.front();
                        botPath.erase(botPath.begin());
                    }
                    botClock.restart();
                }
            }

            // Проверка возможности движения
            if (maze.inBounds(next.first, next.second) && maze.at(next.first, next.second) != WALL) {
                agent = next;
                // Добавление позиции в полный путь
                if (fullAgentPath.empty() || fullAgentPath.back() != agent) {
                    fullAgentPath.push_back(agent);
                }
            }

            // Проверка достижения цели
            bool finish = false;
            if (agent == maze.goal) {
                finish = true;
                if (mode == Mode::PLAYER_VS_BOT) playerWins++;
                justFinished = true;
                showSaveOption = true;
                saveMessage = L"Лабиринт пройден! Выберите 'Сохранить пройденный лабиринт' для сохранения.";
            }
            if (mode == Mode::PLAYER_VS_BOT && bot == maze.goal) {
                finish = true;
                botWins++;
                justFinished = true;
                showSaveOption = true;
                saveMessage = L"Лабиринт пройден! Выберите 'Сохранить пройденный лабиринт' для сохранения.";
            }

            // Отрисовка
            window.clear(sf::Color::White);
            window.draw(escText);

            // Отрисовка времени генерации пути
            if (mode == Mode::BFS || mode == Mode::ASTAR) {
                window.draw(timeText);
            }

            // Отрисовка лабиринта
            if (mode == Mode::PLAYER_VS_BOT) {
                // Два лабиринта для игрока и бота
                drawMaze(window, maze, agent, nullptr, CELL_SIZE, 0);
                drawMaze(window, maze, bot, nullptr, CELL_SIZE, COLS * CELL_SIZE + 20);
            }
            else {
                drawMaze(window, maze, agent, (mode == Mode::BFS || mode == Mode::ASTAR) ? &path : nullptr, CELL_SIZE);
            }

            window.display();

            // Завершение игры
            if (finish) {
                mode = Mode::MENU;
                rowsConfirmed = colsConfirmed = genConfirmed = false;
                selectedOption = 0;
                break;
            }
        }
    }

    return 0;
}