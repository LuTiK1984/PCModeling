using System;
using System.Diagnostics;
using System.Globalization;

//  ФИЗИЧЕСКАЯ МОДЕЛЬ (вид сверху, горизонтальная плоскость):
//
//    • Шайба скользит по льду — движение только в горизонтальной плоскости.
//    • Единственная сила — трение: F = μ·m·g, направление против вектора скорости.
//    • L — расстояние между стенками туннеля (ширина туннеля).
//    • α — угол поворота туннеля (угол между осями секции 1 и секции 2).
//    • b — начальное расстояние от шайбы до ближней стенки.
//    • β — угол начального броска относительно оси туннеля (секции 2).
//    • R — радиус шайбы (учитывается при контакте со стенками).
//    • Отскоки от стенок — упругие с коэффициентом восстановления e.

class Lab02
{
    const double G = 9.81;
    static readonly Random Rng = new Random(2025);

    // Структуры данных


    struct PuckParams
    {
        public double Mass;      // масса шайбы (кг)
        public double Radius;    // радиус шайбы (м)
        public double Mu;        // коэффициент трения об лёд
        public double Restitution; // коэффициент восстановления при ударе о стенку
    }

    struct TunnelParams
    {
        public double L;          // ширина туннеля (м) — расстояние между стенками
        public double XBend;      // расстояние от старта до изгиба (м)
        public double AlphaDeg;   // угол поворота туннеля (°)
        public double TotalLen;   // суммарная длина туннеля (м)
    }

    struct SimResult
    {
        public double RangeAlongTunnel; // дальность вдоль туннеля (м)
        public double StopTime;         // время остановки (с)
        public int WallBounces;      // число отскоков от стенок
        public int BendBounces;      // число прохождений изгиба
        public string StopReason;
    }

    // Ввод / вывод

    static double ReadDouble(string prompt,
        double lo = double.MinValue, double hi = double.MaxValue)
    {
        while (true)
        {
            Console.Write(prompt);
            string s = Console.ReadLine()?.Trim().Replace(',', '.') ?? "";
            if (double.TryParse(s, NumberStyles.Float,
                    CultureInfo.InvariantCulture, out double v)
                && v >= lo && v <= hi) return v;
            Console.WriteLine($"  [!] Введите число в [{lo}; {hi}].");
        }
    }

    static int ReadInt(string prompt, int lo = 1)
    {
        while (true)
        {
            Console.Write(prompt);
            if (int.TryParse(Console.ReadLine(), out int v) && v >= lo) return v;
            Console.WriteLine($"  [!] Введите целое >= {lo}.");
        }
    }

    static void Sep(char c = '-', int n = 80) =>
        Console.WriteLine(new string(c, n));

    static void Pause()
    {
        Console.Write("\n  Нажмите любую клавишу...");
        Console.ReadKey();
    }

    // Значения по умолчанию

    static (PuckParams p, TunnelParams t) Defaults() => (
        new PuckParams
        {
            Mass = 0.17,
            Radius = 0.038,
            Mu = 0.02,
            Restitution = 0.75
        },
        new TunnelParams
        {
            L = 1.0,
            XBend = 5.0,
            AlphaDeg = 30.0,
            TotalLen = 12.0
        }
    );

    // ───────────────────────────────────────────────────────────────────────
    // Аналитическая модель — скольжение по прямому туннелю (без отскоков)
    //
    //  Только трение: a = −μg, v(t) = v₀ − μg·t, x(t) = v₀t − μg·t²/2
    //  Время остановки: T = v₀ / (μg)
    //  Дальность:       S = v₀² / (2μg)
    //
    //  Условие «не вылетает за стенки»: угол β → vy = v₀·sin(β),
    //  шайба долетает до стенки за: t_wall = (L/2 − b − R) / |vy₀|
    //  (если t_wall < T — будет отскок, аналитика не работает)
    // ───────────────────────────────────────────────────────────────────────

    static double Analytical_Range(double v0, double mu)
        => v0 * v0 / (2.0 * mu * G);

    static double Analytical_StopTime(double v0, double mu)
        => v0 / (mu * G);

    // Вектор состояния (прямая) в момент t
    static (double s, double speed) Analytical_StateAt(double t, double v0, double mu)
    {
        double tStop = Analytical_StopTime(v0, mu);
        if (t >= tStop)
            return (Analytical_Range(v0, mu), 0.0);
        double s = v0 * t - 0.5 * mu * G * t * t;
        double v = v0 - mu * G * t;
        return (s, v);
    }

    // Имитационная модель
    //
    //  Шайба задаётся координатами центра (x, y) в системе секции 1.
    //  При переходе в секцию 2 пересчитываем в повёрнутую систему координат.
    //
    //  Уравнения движения (горизонтальная плоскость, метод Эйлера):
    //    |v| = sqrt(vx² + vy²)
    //    ax  = −μ·g·vx/|v|
    //    ay  = −μ·g·vy/|v|
    //    vx += ax·dt,  vy += ay·dt
    //    x  += vx·dt,  y  += vy·dt
    //
    //  Отражение от стенки (y = R или y = L−R):
    //    vy → −e·vy,  vx не меняется
    //
    //  При входе в секцию 2 (x ≥ x_bend):
    //    Поворачиваем вектор скорости на угол α вокруг z-оси.
    //    Стенки секции 2 — перпендикулярны новому направлению.

    static SimResult Simulate(
        PuckParams puck, TunnelParams tunnel,
        double startY, double v0, double betaDeg, double dt,
        bool verbose = false)
    {
        double b = betaDeg * Math.PI / 180.0;
        double x = 0.0;
        double y = startY;            // начальное поперечное положение
        double vx = v0 * Math.Cos(b); // продольная скорость (вперёд)
        double vy = v0 * Math.Sin(b); // поперечная скорость

        double yMin = puck.Radius;               // ближняя стенка (центр шайбы)
        double yMax = tunnel.L - puck.Radius;    // дальняя стенка (центр шайбы)

        const double V_STOP = 0.001;   // порог «стоит»
        int maxSteps = (int)(300.0 / dt);

        int wallBounces = 0;
        int bendBounces = 0;
        bool inSection2 = false;    // прошли ли изгиб
        double t = 0.0;
        double distTraveled = 0.0;      // суммарный путь (для дальности)
        double xStart = x;

        for (int step = 0; step < maxSteps; step++)
        {
            double speed = Math.Sqrt(vx * vx + vy * vy);

            // Остановка
            if (speed < V_STOP)
                return new SimResult
                {
                    RangeAlongTunnel = distTraveled,
                    StopTime = t,
                    WallBounces = wallBounces,
                    BendBounces = bendBounces,
                    StopReason = "остановилась (трение)"
                };

            // Трение (горизонтальная плоскость)
            double ax = -puck.Mu * G * vx / speed;
            double ay = -puck.Mu * G * vy / speed;

            double nvx = vx + ax * dt;
            double nvy = vy + ay * dt;

            // Проверяем смену знака скорости (перетормозили)
            if (Math.Sign(nvx) != Math.Sign(vx) && vx != 0) nvx = 0;
            if (Math.Sign(nvy) != Math.Sign(vy) && vy != 0) nvy = 0;

            double nx = x + vx * dt;
            double ny = y + vy * dt;

            // Отражение от стенок (по y)
            if (ny <= yMin)
            {
                ny = yMin;
                nvy = Math.Abs(nvy) * puck.Restitution;
                wallBounces++;
            }
            else if (ny >= yMax)
            {
                ny = yMax;
                nvy = -Math.Abs(nvy) * puck.Restitution;
                wallBounces++;
            }

            // Переход через изгиб
            if (!inSection2 && nx >= tunnel.XBend)
            {
                inSection2 = true;
                bendBounces++;

                // Поворачиваем вектор скорости на угол α
                double alpha = tunnel.AlphaDeg * Math.PI / 180.0;
                double cosA = Math.Cos(alpha);
                double sinA = Math.Sin(alpha);
                double newVx = nvx * cosA - nvy * sinA;
                double newVy = nvx * sinA + nvy * cosA;
                nvx = newVx;
                nvy = newVy;

                // После поворота снова начинаем отсчёт поперечной координаты
                // y остаётся в пределах [yMin; yMax] (ширина туннеля не меняется)
            }

            // Конец туннеля
            if (distTraveled + speed * dt >= tunnel.TotalLen)
                return new SimResult
                {
                    RangeAlongTunnel = tunnel.TotalLen,
                    StopTime = t,
                    WallBounces = wallBounces,
                    BendBounces = bendBounces,
                    StopReason = "вылетела из туннеля"
                };

            // Обновление состояния
            distTraveled += speed * dt;
            x = nx; y = ny;
            vx = nvx; vy = nvy;
            t += dt;

            // Вывод трассы
            if (verbose && step % Math.Max(1, (int)(0.1 / dt)) == 0)
                Console.WriteLine(
                    $"    t={t,6:F3}с  x={x,7:F3}м  y={y,6:F3}м  " +
                    $"vx={vx,7:F3}м/с  vy={vy,7:F3}м/с  S={distTraveled,6:F3}м");
        }

        return new SimResult
        {
            RangeAlongTunnel = distTraveled,
            StopTime = t,
            WallBounces = wallBounces,
            BendBounces = bendBounces,
            StopReason = "истекло максимальное время"
        };
    }

    // Статистика

    static double Avg(double[] a)
    { double s = 0; foreach (var v in a) s += v; return s / a.Length; }
    static double ArrMin(double[] a)
    { double m = a[0]; foreach (var v in a) if (v < m) m = v; return m; }
    static double ArrMax(double[] a)
    { double m = a[0]; foreach (var v in a) if (v > m) m = v; return m; }

    //  ПУНКТ 1 — Теоретические сведения

    static void MenuTheory()
    {
        Console.WriteLine("=== ТЕОРЕТИЧЕСКИЕ СВЕДЕНИЯ ===\n");

        Console.WriteLine("1. СОДЕРЖАТЕЛЬНАЯ ПОСТАНОВКА ЗАДАЧИ");
        Sep('-', 60);
        Console.WriteLine("  Разработать математическую модель полёта хоккейной шайбы в туннеле.");
        Console.WriteLine("  Шайба скользит по льду — движение в горизонтальной плоскости.");
        Console.WriteLine("  Туннель имеет прямолинейный участок и поворот под углом α.");
        Console.WriteLine("  Модель должна:");
        Console.WriteLine("    • вычислять положение шайбы в любой момент времени;");
        Console.WriteLine("    • определять дальность скольжения при разных начальных параметрах.");
        Console.WriteLine("  Исходные данные:");
        Console.WriteLine("    • масса m и радиус R шайбы;");
        Console.WriteLine("    • коэффициент трения шайбы об лёд μ;");
        Console.WriteLine("    • начальное положение, скорость v₀ и угол β броска;");
        Console.WriteLine("    • ширина туннеля L, расстояние до поворота x_bend, угол поворота α.\n");

        Console.WriteLine("2. КОНЦЕПТУАЛЬНАЯ ПОСТАНОВКА ЗАДАЧИ");
        Sep('-', 60);
        Console.WriteLine("  Гипотезы:");
        Console.WriteLine("  1. Шайба — материальная точка; радиус R учитывается при касании стенок.");
        Console.WriteLine("  2. Движение — в горизонтальной плоскости (вид сверху).");
        Console.WriteLine("     Нет вертикальных колебаний, нет подъёмов/спусков.");
        Console.WriteLine("  3. Единственная активная сила — трение об лёд:");
        Console.WriteLine("       F_тр = μ·m·g,  направлена ПРОТИВ вектора скорости.");
        Console.WriteLine("  4. Туннель состоит из двух прямолинейных секций");
        Console.WriteLine("     одинаковой ширины L, соединённых изгибом под углом α.");
        Console.WriteLine("  5. Стенки — абсолютно жёсткие; отскоки частично-упругие (коэф. e).");
        Console.WriteLine("  6. Начальный бросок: шайба движется со скоростью v₀ под углом β");
        Console.WriteLine("     к оси первой секции туннеля.\n");
        Console.WriteLine("  Искомые параметры:");
        Console.WriteLine("    x(t), y(t) — координаты центра шайбы;");
        Console.WriteLine("    S — суммарная дальность скольжения вдоль туннеля.\n");

        Console.WriteLine("3. МАТЕМАТИЧЕСКАЯ ПОСТАНОВКА ЗАДАЧИ");
        Sep('-', 60);
        Console.WriteLine("  а) Уравнения движения (горизонтальная плоскость):");
        Console.WriteLine("       |v| = √(vx² + vy²)");
        Console.WriteLine("       dvx/dt = −μ·g·vx/|v|");
        Console.WriteLine("       dvy/dt = −μ·g·vy/|v|");
        Console.WriteLine("       dx/dt = vx,  dy/dt = vy\n");
        Console.WriteLine("  б) Начальные условия:");
        Console.WriteLine("       x(0) = 0,    y(0) = b  (начальное попер. смещение)");
        Console.WriteLine("       vx(0) = v₀·cos(β),  vy(0) = v₀·sin(β)\n");
        Console.WriteLine("  в) Ограничения туннеля (центр шайбы):");
        Console.WriteLine("       R ≤ y ≤ L − R  (стенки)");
        Console.WriteLine("       При y = R:   vy → +e·|vy|  (отскок от нижней стенки)");
        Console.WriteLine("       При y = L−R: vy → −e·|vy|  (отскок от верхней стенки)\n");
        Console.WriteLine("  г) Изгиб туннеля при x = x_bend:");
        Console.WriteLine("       Вектор скорости поворачивается на угол α:");
        Console.WriteLine("       [vx'] = [cos α  −sin α] [vx]");
        Console.WriteLine("       [vy']   [sin α   cos α] [vy]\n");
        Console.WriteLine("  д) Условие остановки: |v| < ε  (v ~ 0)\n");
        Console.WriteLine("  е) Дальность: S = ∫|v|dt  (суммарный путь вдоль туннеля)\n");

        Console.WriteLine("4. КАЧЕСТВЕННЫЙ АНАЛИЗ И КОРРЕКТНОСТЬ");
        Sep('-', 60);
        Console.WriteLine("  а) Контроль размерностей:");
        Console.WriteLine("       m·(dv/dt) = F_тр  →  [кг·м/с²] = [Н]  ✓");
        Console.WriteLine("       dr/dt = v          →  [м/с] = [м/с]     ✓\n");
        Console.WriteLine("  б) Замкнутость:");
        Console.WriteLine("       4 уравнения (2 динамики + 2 кинематики)");
        Console.WriteLine("       4 неизвестных (x, y, vx, vy)  ✓\n");
        Console.WriteLine("  в) Предельные случаи:");
        Console.WriteLine("       μ = 0 → шайба скользит вечно (нет остановки)  ✓");
        Console.WriteLine("       β = 0 → vy = 0 → шайба не касается стенок  ✓");
        Console.WriteLine("       v₀ → 0 → S → 0  ✓");
        Console.WriteLine("       L → ∞ → шайба никогда не касается стенок  ✓\n");

        Console.WriteLine("5. АНАЛИТИЧЕСКОЕ РЕШЕНИЕ (прямой туннель, β = 0)");
        Sep('-', 60);
        Console.WriteLine("  При β = 0 (бросок строго вдоль туннеля) и vy = 0:");
        Console.WriteLine("    Трение: a = −μ·g  (вдоль x)");
        Console.WriteLine("    v(t) = v₀ − μ·g·t");
        Console.WriteLine("    x(t) = v₀·t − μ·g·t²/2\n");
        Console.WriteLine("    Время остановки:  T = v₀ / (μ·g)");
        Console.WriteLine("    Дальность:        S = v₀² / (2·μ·g)\n");
        Console.WriteLine("  Для произвольного β — аналитического решения в замкнутой форме");
        Console.WriteLine("  не существует (отскоки от стенок делают задачу кусочно-линейной).");
        Console.WriteLine("  Используем имитационную модель (шаговое интегрирование).");
    }

    //  ПУНКТ 2 — Аналитическая модель (β = 0, без отскоков)

    static void MenuAnalytical()
    {
        Console.WriteLine("=== АНАЛИТИЧЕСКАЯ МОДЕЛЬ (β=0, прямой туннель) ===\n");
        Console.WriteLine("  Формула: S = v₀² / (2·μ·g),  T = v₀ / (μ·g)\n");

        int n = ReadInt("  Количество экспериментов (1 = ручной ввод): ");
        Console.WriteLine();

        Sep();
        Console.WriteLine(
            $"  {"N",-5} {"v₀ (м/с)",-12} {"μ",-8} " +
            $"{"T (с)",-12} {"S (м)",-14} {"При β=0"}");
        Sep();

        double[] ranges = new double[n];

        for (int i = 0; i < n; i++)
        {
            double v0, mu;
            if (n == 1)
            {
                v0 = ReadDouble("  Начальная скорость v₀ (м/с): ", 0.01);
                mu = ReadDouble("  Коэф. трения μ             : ", 0.001, 1.0);
            }
            else
            {
                v0 = Math.Round(Rng.NextDouble() * 25 + 3, 1);    // [3..28]
                mu = Math.Round(Rng.NextDouble() * 0.04 + 0.01, 3); // [0.01..0.05]
            }

            double T = Analytical_StopTime(v0, mu);
            double S = Analytical_Range(v0, mu);
            ranges[i] = S;

            Console.WriteLine(
                $"  {i + 1,-5} {v0,-12:F2} {mu,-8:F3} " +
                $"{T,-12:F3} {S,-14:F4} β=0 (без отскоков)");
        }

        Sep();

        if (n > 1)
        {
            Console.WriteLine($"\n  Средняя дальность : {Avg(ranges):F4} м");
            Console.WriteLine($"  Минимум           : {ArrMin(ranges):F4} м");
            Console.WriteLine($"  Максимум          : {ArrMax(ranges):F4} м");
        }

        Console.WriteLine(
            "\n  ВЫВОД: При β=0 дальность зависит только от v₀ и μ." +
            "\n  Чем меньше трение — тем дальше скользит шайба." +
            "\n  Это верхняя граница дальности: любой ненулевой угол β" +
            "\n  приводит к отскокам и дополнительным потерям энергии.");
    }

    //  ПУНКТ 3 — Имитационная модель

    static void MenuSimulation()
    {
        Console.WriteLine("=== ИМИТАЦИОННАЯ МОДЕЛЬ (трение + стенки + поворот туннеля) ===\n");

        int n = ReadInt("  Количество экспериментов (1 = ручной ввод): ");

        PuckParams puck;
        TunnelParams tunnel;
        double dt;
        double startY, v0, beta;

        if (n == 1)
        {
            Console.WriteLine("\n  --- Параметры шайбы ---");
            puck.Mass = ReadDouble("  Масса m (кг)               [0.17]  : ", 0.001);
            puck.Radius = ReadDouble("  Радиус R (м)               [0.038] : ", 0.001);
            puck.Mu = ReadDouble("  Коэф. трения μ             [0.02]  : ", 0.001, 1.0);
            puck.Restitution = ReadDouble("  Коэф. восст. e (0..1)      [0.75]  : ", 0.0, 1.0);

            Console.WriteLine("\n  --- Параметры туннеля ---");
            tunnel.L = ReadDouble("  Ширина туннеля L (м)       [1.0]   : ", 0.1);
            tunnel.XBend = ReadDouble("  Расст. до поворота x_bend  [5.0]   : ", 0.1);
            tunnel.AlphaDeg = ReadDouble("  Угол поворота α (°)        [30]    : ", 1.0, 179.0);
            tunnel.TotalLen = ReadDouble("  Общая длина туннеля (м)    [12.0]  : ", 0.5);

            Console.WriteLine("\n  --- Начальные условия ---");
            startY = ReadDouble($"  Попер. позиция y₀ (м, R..{tunnel.L - puck.Radius:F3}): ",
                                 puck.Radius, tunnel.L - puck.Radius);
            v0 = ReadDouble("  Начальная скорость v₀ (м/с)          : ", 0.01);
            beta = ReadDouble("  Угол β к оси туннеля (°, от −45 до 45): ", -45.0, 45.0);
            dt = ReadDouble("  Шаг моделирования dt (с)  [0.001]    : ", 1e-7);

            Console.Write("\n  Показывать трассу движения? [д/н]: ");
            bool verbose = Console.ReadLine()?.Trim().ToLower().StartsWith("д") ?? false;

            Console.WriteLine();
            var r = Simulate(puck, tunnel, startY, v0, beta, dt, verbose);

            double aRange = Analytical_Range(v0, puck.Mu);
            Sep();
            Console.WriteLine($"  Дальность (имитация)         : {r.RangeAlongTunnel:F4} м");
            Console.WriteLine($"  Дальность (аналит., β=0)     : {aRange:F4} м");
            Console.WriteLine($"  Потери от отскоков и угла β  : {aRange - r.RangeAlongTunnel:F4} м");
            Console.WriteLine($"  Время скольжения             : {r.StopTime:F3} с");
            Console.WriteLine($"  Отскоков от стенок           : {r.WallBounces}");
            Console.WriteLine($"  Прошла через изгиб           : {(r.BendBounces > 0 ? "да" : "нет")}");
            Console.WriteLine($"  Причина остановки            : {r.StopReason}");

            bool passedBend = r.BendBounces > 0;
            Console.WriteLine(
                "\n  ВЫВОД:" +
                $"\n  Шайба проехала {r.RangeAlongTunnel:F2} м и {r.StopReason}." +
                (passedBend
                    ? "\n  Шайба прошла через поворот туннеля."
                    : "\n  Шайба не дошла до поворота туннеля.") +
                $"\n  Из-за ненулевого угла β={beta}° произошло {r.WallBounces} отскоков от стенок." +
                $"\n  Потери на отскоки и трение: {aRange - r.RangeAlongTunnel:F2} м " +
                $"({(aRange > 0 ? (aRange - r.RangeAlongTunnel) / aRange * 100 : 0):F1}%).");
        }
        else
        {
            (puck, tunnel) = Defaults();
            dt = 0.001;
            Console.WriteLine($"\n  Параметры по умолчанию:");
            Console.WriteLine($"  Шайба: m={puck.Mass}кг  R={puck.Radius}м  μ={puck.Mu}  e={puck.Restitution}");
            Console.WriteLine(
                $"  Туннель: L={tunnel.L}м  x_bend={tunnel.XBend}м  α={tunnel.AlphaDeg}°  длина={tunnel.TotalLen}м");
            Console.WriteLine($"  dt = {dt} с\n");

            Sep();
            Console.WriteLine(
                $"  {"N",-4} {"y₀",-7} {"v₀",-8} {"β(°)",-8} " +
                $"{"S_имит(м)",-12} {"S_аналит(м)",-14} {"Потери(м)",-11} " +
                $"{"Отск.",-7} {"Поворот",-9} {"Остановка"}");
            Sep();

            double[] losses = new double[n];

            for (int i = 0; i < n; i++)
            {
                startY = Math.Round(puck.Radius + Rng.NextDouble()
                         * (tunnel.L - 2 * puck.Radius), 3);
                v0 = Math.Round(Rng.NextDouble() * 20 + 5, 1);
                beta = Math.Round((Rng.NextDouble() - 0.5) * 60, 1);  // [−30..30]°

                var r = Simulate(puck, tunnel, startY, v0, beta, dt);
                double ar = Analytical_Range(v0, puck.Mu);
                double loss = ar - r.RangeAlongTunnel;
                losses[i] = loss;

                string reason = r.StopReason.Length > 18
                    ? r.StopReason.Substring(0, 15) + "..."
                    : r.StopReason;

                Console.WriteLine(
                    $"  {i + 1,-4} {startY,-7:F3} {v0,-8:F1} {beta,-8:F1} " +
                    $"{r.RangeAlongTunnel,-12:F4} {ar,-14:F4} {loss,-11:F4} " +
                    $"{r.WallBounces,-7} {(r.BendBounces > 0 ? "да" : "нет"),-9} {reason}");
            }

            Sep();
            Console.WriteLine($"\n  Средние потери (стенки + угол): {Avg(losses):F4} м");
            Console.WriteLine($"  Мин. потери: {ArrMin(losses):F4} м   Макс.: {ArrMax(losses):F4} м");
            Console.WriteLine(
                "\n  ВЫВОД:" +
                "\n  1. Дальность всегда ≤ аналитической (β=0, без отскоков)." +
                "\n  2. Потери растут с ростом |β|: больше угол → больше отскоков → больше потерь." +
                "\n  3. Поворот туннеля уменьшает дальность: часть кинетической" +
                "\n     энергии тратится на поперечное движение после изгиба." +
                "\n  4. При μ↓ шайба дальше и чаще достигает поворота.");
        }
    }

    //  ПУНКТ 4 — Положение шайбы в момент t (аналитика, β=0)

    static void MenuPositionAt()
    {
        Console.WriteLine("=== ПОЛОЖЕНИЕ ШАЙБЫ В МОМЕНТ t (аналитика, β=0) ===\n");

        double v0 = ReadDouble("  v₀ (м/с)  : ", 0.01);
        double mu = ReadDouble("  μ         : ", 0.001, 1.0);

        double T = Analytical_StopTime(v0, mu);
        Console.WriteLine($"\n  Время остановки T = {T:F4} с\n");

        int rows = ReadInt("  Число строк таблицы: ");
        Sep();
        Console.WriteLine(
            $"  {"t (с)",-12} {"s (м)",-14} {"v (м/с)",-14} {"v/v₀ (%)",-12}");
        Sep();

        for (int i = 0; i <= rows; i++)
        {
            double t = T * i / rows;
            var (s, spd) = Analytical_StateAt(t, v0, mu);
            Console.WriteLine(
                $"  {t,-12:F4} {s,-14:F4} {spd,-14:F4} {spd / v0 * 100,-12:F2}");
        }

        Sep();
        Console.WriteLine(
            "\n  ВЫВОД: Скорость убывает линейно (постоянное ускорение трения)." +
            "\n  Путь — квадратичная зависимость от времени." +
            "\n  Половина дальности проходится за t = T·(1 − 1/√2) ≈ 0.29·T.");
    }

    //  ГЛАВНОЕ МЕНЮ
    static void Main()
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;

        while (true)
        {
            Console.Clear();
            Sep('=');
            Console.WriteLine("  ЛАБОРАТОРНАЯ РАБОТА №2 — ПОСТРОЕНИЕ МАТЕМАТИЧЕСКОЙ МОДЕЛИ");
            Console.WriteLine("  Задача: скольжение хоккейной шайбы в туннеле с поворотом");
            Sep('=');
            Console.WriteLine();
            Console.WriteLine("  1. Теория (постановки задачи + корректность + аналитика)");
            Console.WriteLine("  2. Аналитическая модель     (β=0, без отскоков)");
            Console.WriteLine("  3. Имитационная модель      (трение + стенки + поворот)");
            Console.WriteLine("  4. Положение шайбы в момент t");
            Console.WriteLine("  0. Выход");
            Console.WriteLine();
            Console.Write("  Ваш выбор: ");

            string c = Console.ReadLine()?.Trim() ?? "";
            Console.Clear();

            switch (c)
            {
                case "1": MenuTheory(); break;
                case "2": MenuAnalytical(); break;
                case "3": MenuSimulation(); break;
                case "4": MenuPositionAt(); break;
                case "0": return;
                default: Console.WriteLine("  Неверный ввод."); break;
            }

            Pause();
        }
    }
}