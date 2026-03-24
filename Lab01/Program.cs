using System;
using System.Diagnostics;
using System.Globalization;

class Lab01
{
    const double G = 9.81;
    static readonly Random Rng = new Random();

    // 1.1 Аналитика: L = v0^2 * sin(2a) / g
    static double Projectile_Analytical(double v0, double angleDeg)
    {
        double a = angleDeg * Math.PI / 180.0;
        return v0 * v0 * Math.Sin(2 * a) / G;
    }

    // 1.2 Имитация: шаговое интегрирование + линейная интерполяция на последнем шаге
    static (double L, long steps, double timeUs) Projectile_Simulation(
        double v0, double angleDeg, double dt)
    {
        double a = angleDeg * Math.PI / 180.0;
        double vx = v0 * Math.Cos(a);
        double vy = v0 * Math.Sin(a);
        double x = 0, y = 0;
        double xp = 0, yp = 0, vyp = vy;
        long steps = 0;

        var sw = Stopwatch.StartNew();
        do
        {
            xp = x; yp = y; vyp = vy;
            x += vx * dt;
            y += vy * dt;
            vy -= G * dt;
            steps++;
        } while (y >= 0);
        sw.Stop();

        double L = xp + vx * yp / Math.Abs(vyp);
        double us = sw.ElapsedTicks * 1_000_000.0 / Stopwatch.Frequency;
        return (L, steps, us);
    }

    // Аналитика площади пересечения круга R=8 и прямоугольника 26x8
    static double Area_Analytical()
    {
        const double R = 8.0, BO = 4.0;          // BO = половина высоты прямоугольника
        double AB = Math.Sqrt(R * R - BO * BO); // теорема Пифагора
        double S_ABO = 0.5 * AB * BO;              // прямоугольный треугольник
        double alpha = Math.Asin(BO / R);           // угол AOC
        double S_AOC = 0.5 * R * R * alpha;         // сектор
        return 4.0 * (S_ABO + S_AOC);
    }

    // Монте-Карло для той же фигуры
    static double Area_MonteCarlo(int n,
        double xMin, double xMax, double yMin, double yMax)
    {
        const double R = 8.0;
        int hits = 0;
        for (int i = 0; i < n; i++)
        {
            double x = xMin + Rng.NextDouble() * (xMax - xMin);
            double y = yMin + Rng.NextDouble() * (yMax - yMin);
            if (x * x + y * y <= R * R &&
                x >= -13 && x <= 13 && y >= -4 && y <= 4)
                hits++;
        }
        return (xMax - xMin) * (yMax - yMin) * (double)hits / n;
    }

    
    // Ввод данных
   
    static double ReadDouble(string prompt,
        double lo = double.MinValue, double hi = double.MaxValue)
    {
        while (true)
        {
            Console.Write(prompt);
            string raw = Console.ReadLine()?.Trim().Replace(',', '.') ?? "";
            if (double.TryParse(raw, NumberStyles.Float,
                    CultureInfo.InvariantCulture, out double v)
                && v >= lo && v <= hi) return v;
            Console.WriteLine($"  [!] Введите число в диапазоне [{lo}; {hi}].");
        }
    }

    static int ReadInt(string prompt, int lo = 1, int hi = int.MaxValue)
    {
        while (true)
        {
            Console.Write(prompt);
            if (int.TryParse(Console.ReadLine(), out int v) && v >= lo && v <= hi)
                return v;
            Console.WriteLine($"  [!] Введите целое число в диапазоне [{lo}; {hi}].");
        }
    }

    static (double v0, double angle) RandomProjectileParams()
    {
        double v0 = Math.Round(Rng.NextDouble() * 90 + 10, 1);  // [10..100]
        double angle = Math.Round(Rng.NextDouble() * 70 + 10, 1);  // [10..80] deg
        return (v0, angle);
    }

    
    // Вспомогательные функции

    static void Sep(char c = '-', int n = 80) =>
        Console.WriteLine(new string(c, n));

    static void Pause()
    {
        Console.Write("\n  Нажмите любую клавишу для возврата в меню...");
        Console.ReadKey();
    }

    static double Avg(double[] a)
    { double s = 0; foreach (var v in a) s += v; return s / a.Length; }

    static double Std(double[] a)
    {
        double m = Avg(a), s = 0;
        foreach (var v in a) s += (v - m) * (v - m);
        return Math.Sqrt(s / a.Length);
    }

    static double ArrMin(double[] a)
    { double m = a[0]; foreach (var v in a) if (v < m) m = v; return m; }

    static double ArrMax(double[] a)
    { double m = a[0]; foreach (var v in a) if (v > m) m = v; return m; }

    static string Quality(double errPct)
    {
        if (errPct < 0.01) return "Отлично  (< 0.01%)";
        if (errPct < 0.1) return "Хорошо   (< 0.1%)";
        if (errPct < 1.0) return "Приемл.  (< 1%)";
        if (errPct < 5.0) return "Умеренно (< 5%)";
        return "Плохо    (>= 5%)";
    }

    
    //  ПУНКТ 1 — Аналитическая модель: дальность полёта
    
    static void Menu1()
    {
        Console.WriteLine("=== Пункт 1: Аналитическая модель — дальность полёта тела ===\n");
        Console.WriteLine("  Формула: L = v0^2 * sin(2*alpha) / g\n");

        int total = ReadInt("  Количество экспериментов (1 = ручной ввод): ");
        Console.WriteLine();

        Sep();
        Console.WriteLine(
            $"  {"N",-5} {"v0 (м/с)",-13} {"alpha (°)",-12} {"L (м)",-16}");
        Sep();

        double[] Ls = new double[total];

        for (int i = 0; i < total; i++)
        {
            double v0, angle;
            if (total == 1)
            {
                v0 = ReadDouble("  Начальная скорость v0 (м/с): ", 0.001);
                angle = ReadDouble("  Угол alpha (от 0 до 90 градусов): ", 0.001, 89.999);
            }
            else
            {
                (v0, angle) = RandomProjectileParams();
            }
            double L = Projectile_Analytical(v0, angle);
            Ls[i] = L;
            Console.WriteLine($"  {i + 1,-5} {v0,-13:F2} {angle,-12:F2} {L,-16:F4}");
        }

        Sep();

        if (total > 1)
        {
            Console.WriteLine($"\n  Среднее значение L   : {Avg(Ls):F4} м");
            Console.WriteLine($"  Минимум              : {ArrMin(Ls):F4} м");
            Console.WriteLine($"  Максимум             : {ArrMax(Ls):F4} м");
            Console.WriteLine($"  Стандарт. отклонение : {Std(Ls):F4} м");
        }

        Console.WriteLine(
            "\n  ВЫВОД:" +
            "\n  Аналитическая модель даёт точное замкнутое решение без погрешности." +
            "\n  Единственный источник ошибки — машинное округление (~1e-15)." +
            "\n  Модель мгновенна в вычислении и не требует задания шага интегрирования." +
            "\n  Недостаток: применима лишь к задачам, допускающим аналитическое решение.");
    }

    
    //  ПУНКТ 2 — Имитационная модель: дальность полёта
    
    static void Menu2()
    {
        Console.WriteLine("=== Пункт 2: Имитационная модель — дальность полёта тела ===\n");
        Console.WriteLine("  Шаговое интегрирование. На посл. шаге — линейная интерполяция.\n");

        int total = ReadInt("  Количество экспериментов (1 = ручной ввод): ");

        double fixDt = 0;
        if (total > 1)
            fixDt = ReadDouble("  Шаг dt для всех экспериментов (с), напр. 0.01: ", 1e-9);

        Console.WriteLine();
        Sep();
        Console.WriteLine(
            $"  {"N",-4} {"v0",-8} {"a(°)",-8} {"dt",-10} " +
            $"{"L_имит(м)",-14} {"L_аналит(м)",-15} {"Погр.(%)",-12} {"Оценка"}");
        Sep();

        double[] errs = new double[total];

        for (int i = 0; i < total; i++)
        {
            double v0, angle, dt;
            if (total == 1)
            {
                v0 = ReadDouble("  v0 (м/с): ", 0.001);
                angle = ReadDouble("  alpha (°): ", 0.001, 89.999);
                dt = ReadDouble("  Шаг dt (с): ", 1e-9);
            }
            else
            {
                (v0, angle) = RandomProjectileParams();
                dt = fixDt;
            }

            var (Ls, _, _) = Projectile_Simulation(v0, angle, dt);
            double La = Projectile_Analytical(v0, angle);
            double err = Math.Abs(La - Ls) / La * 100;
            errs[i] = err;

            Console.WriteLine(
                $"  {i + 1,-4} {v0,-8:F1} {angle,-8:F1} {dt,-10:G3} " +
                $"{Ls,-14:F4} {La,-15:F4} {err,-12:F4} {Quality(err)}");
        }

        Sep();

        if (total > 1)
        {
            double avgErr = Avg(errs);
            Console.WriteLine($"\n  Средняя погрешность : {avgErr:F4} %");
            Console.WriteLine($"  Макс. погрешность   : {ArrMax(errs):F4} %");
            Console.WriteLine($"\n  Итоговая оценка: {Quality(avgErr)}");
        }

        Console.WriteLine(
            "\n  ВЫВОД:" +
            "\n  Имитационная модель воспроизводит физику пошагово." +
            "\n  При уменьшении dt погрешность снижается, но число шагов" +
            "\n  и время работы растут обратно пропорционально dt." +
            "\n  Преимущество: применима к задачам без аналитического решения.");
    }

    
    //  ПУНКТ 3 — Аналитическая модель: площадь фигуры
    
    static void Menu3()
    {
        Console.WriteLine("=== Пункт 3: Аналитическая модель — площадь фигуры ===\n");
        Console.WriteLine("  Фигура: пересечение круга (R=8) и прямоугольника (26x8), центр — начало координат\n");

        const double R = 8.0, BO = 4.0;
        double AB = Math.Sqrt(R * R - BO * BO);
        double S_ABO = 0.5 * AB * BO;
        double alphA = Math.Asin(BO / R);
        double S_AOC = 0.5 * R * R * alphA;
        double S = 4.0 * (S_ABO + S_AOC);
        double exact = 32 * Math.Sqrt(3) + 64 * Math.PI / 3;

        Console.WriteLine("  Пошаговый расчёт:");
        Console.WriteLine($"    AO  = R                         = {R:F4}  (радиус окружности)");
        Console.WriteLine($"    BO  = высота_прям / 2           = {BO:F4}  (половина высоты)");
        Console.WriteLine($"    AB  = sqrt(AO^2 - BO^2)         = {AB:F6}  (= 4*sqrt(3))");
        Console.WriteLine($"    S_ABO = AB * BO / 2             = {S_ABO:F6}");
        Console.WriteLine($"    angle_AOC = arcsin(BO / R)      = {alphA * 180 / Math.PI:F4}°  (= 30° = pi/6)");
        Console.WriteLine($"    S_AOC = 0.5 * R^2 * angle_AOC  = {S_AOC:F6}");

        Sep();
        Console.WriteLine(
            $"\n  S = 4 * (S_ABO + S_AOC)" +
            $"\n  S = 4 * ({S_ABO:F4} + {S_AOC:F4})" +
            $"\n\n  >>> S = {S:F8} м²" +
            $"\n  >>> Проверка (32*sqrt(3) + 64*pi/3) = {exact:F8} м²" +
            $"\n  >>> Расхождение (машинная ошибка): {Math.Abs(S - exact):E3} м²");

        Console.WriteLine(
            "\n  ВЫВОД:" +
            "\n  Аналитический метод даёт точный ответ для фигур с известной геометрией." +
            "\n  Для простых пересечений кривых и прямоугольников метод эффективен." +
            "\n  При усложнении фигуры (нет замкнутой формулы) метод неприменим —" +
            "\n  в таких случаях прибегают к численному интегрированию или Монте-Карло.");
    }

    
    //  ПУНКТ 4 — Монте-Карло: площадь фигуры
    
    static void Menu4()
    {
        Console.WriteLine("=== Пункт 4: Метод Монте-Карло — площадь фигуры ===\n");
        Console.WriteLine("  Фигура: пересечение круга (R=8) и прямоугольника (26x8)\n");

        int seriesCount = ReadInt("  Количество экспериментов (1 = ручной ввод): ");

        double analytical = Area_Analytical();
        Console.WriteLine($"\n  Аналитическое значение S = {analytical:F6} м²\n");

        // Ограничивающий прямоугольник
        double xMin, xMax, yMin, yMax;

        if (seriesCount == 1)
        {
            Console.WriteLine("  Задайте ограничивающий прямоугольник для выбора точек:");
            xMin = ReadDouble("    xMin (напр. -13) : ");
            xMax = ReadDouble("    xMax (напр.  13) : ", xMin + 0.001);
            yMin = ReadDouble("    yMin (напр.  -8) : ");
            yMax = ReadDouble("    yMax (напр.   8) : ", yMin + 0.001);
        }
        else
        {
            xMin = -13; xMax = 13; yMin = -8; yMax = 8;
            Console.WriteLine($"  Область: x in [-13;13], y in [-8;8]  (S_bbox = 416)\n");
        }

        double bboxArea = (xMax - xMin) * (yMax - yMin);

        // Набор значений N
        int[] nValues;
        if (seriesCount == 1)
        {
            int singleN = ReadInt("    N (число случайных точек): ");
            nValues = new[] { singleN };
        }
        else
        {
            Console.WriteLine("\n  Набор значений N:");
            Console.WriteLine("    [1] Стандартный (100, 1k, 10k, 100k, 1M)");
            Console.WriteLine("    [2] Ввести вручную");
            Console.Write("  Выбор: ");
            string nc = Console.ReadLine()?.Trim() ?? "1";

            if (nc == "2")
            {
                int cnt = ReadInt("  Сколько значений N: ");
                nValues = new int[cnt];
                for (int i = 0; i < cnt; i++)
                    nValues[i] = ReadInt($"    N[{i + 1}] = ");
                Array.Sort(nValues);
            }
            else
            {
                nValues = new[] { 100, 1_000, 10_000, 100_000, 1_000_000 };
            }
        }

        Console.WriteLine();
        Sep();

        if (seriesCount == 1)
        {
            // Один результат
            int N = nValues[0];
            double Sm = Area_MonteCarlo(N, xMin, xMax, yMin, yMax);
            double err = Math.Abs(analytical - Sm) / analytical * 100;

            Console.WriteLine($"\n  N = {N,-12}  S ~ {Sm:F6} м²   Погрешность = {err:F4} %");
            Console.WriteLine($"\n  Оценка: {Quality(err)}");
        }
        else
        {
            // Таблица: для каждого N проводим seriesCount испытаний
            Console.WriteLine(
                $"  {"N",-13} {"Ср. S",-14} {"Мин",-12} {"Макс",-12} " +
                $"{"Ст.откл.",-12} {"Погр.%",-10} {"Оценка"}");
            Sep();

            double[] allAvgErrors = new double[nValues.Length];
            int idx = 0;

            foreach (int N in nValues)
            {
                double[] res = new double[seriesCount];
                for (int s = 0; s < seriesCount; s++)
                    res[s] = Area_MonteCarlo(N, xMin, xMax, yMin, yMax);

                double mean = Avg(res);
                double errPct = Math.Abs(analytical - mean) / analytical * 100;
                allAvgErrors[idx++] = errPct;

                Console.WriteLine(
                    $"  {N,-13} {mean,-14:F4} {ArrMin(res),-12:F4} {ArrMax(res),-12:F4} " +
                    $"{Std(res),-12:F4} {errPct,-10:F4} {Quality(errPct)}");
            }

            Sep();

            // Автоматический вывод на основе данных
            double bestErr = ArrMin(allAvgErrors);
            double worstErr = ArrMax(allAvgErrors);
            double hitRate = analytical / bboxArea * 100;

            Console.WriteLine($"\n  Аналитическое значение : {analytical:F4} м²");
            Console.WriteLine($"  Площадь bbox           : {bboxArea:F0} м²");
            Console.WriteLine($"  Доля попаданий (~)     : {hitRate:F1}%");
            Console.WriteLine($"\n  Наилучший результат    : погрешность {bestErr:F4}%");
            Console.WriteLine($"  Наихудший результат    : погрешность {worstErr:F4}%");

            Console.WriteLine(
                "\n  ВЫВОД:" +
                "\n  1. С ростом N погрешность убывает как 1/sqrt(N): чтобы снизить" +
                "\n     ошибку вдесятеро — N нужно увеличить в 100 раз." +
                $"\n  2. При данной области bbox={bboxArea:F0} доля попаданий ~{hitRate:F1}%." +
                "\n     Уменьшение bbox повышает долю попаданий и снижает дисперсию." +
                "\n  3. Метод Монте-Карло применим к любым фигурам, включая случаи," +
                "\n     где аналитический расчёт невозможен.");
        }
    }


    //  Метод Монте-Карло — влияние области и N

    static void Menu5()
    {
        Console.WriteLine("=== Пункт 5 (доп.): Монте-Карло — влияние области и N ===\n");
        Console.WriteLine("  Фигура: пересечение круга (R=8) и прямоугольника (26x8)\n");

        int seriesCount = ReadInt("  Количество повторов на каждую конфигурацию (напр. 10): ");

        double analytical = Area_Analytical();
        Console.WriteLine($"\n  Аналитическое значение S = {analytical:F6} м²\n");

        // Фиксированные варианты ограничивающих областей
        var boxes = new (string label, double xMin, double xMax, double yMin, double yMax)[]
        {
            ("[-8;8]x[-8;8]   S=256",   -8,  8,  -8,  8),
            ("[-13;13]x[-4;4] S=208",  -13, 13,  -4,  4),
            ("[-13;13]x[-8;8] S=416",  -13, 13,  -8,  8),   
            ("[-20;20]x[-20;20] S=1600",-20, 20, -20, 20),
        };

        int[] nValues = { 100, 1_000, 10_000, 100_000, 1_000_000 };

        foreach (var box in boxes)
        {
            double bboxArea = (box.xMax - box.xMin) * (box.yMax - box.yMin);
            double hitRate = analytical / bboxArea * 100;

            Console.WriteLine();
            Console.WriteLine($"  Область: {box.label}   Доля попаданий ~{hitRate:F1}%");
            Sep();
            Console.WriteLine(
                $"  {"N",-13} {"Ср. S",-14} {"Мин",-12} {"Макс",-12} " +
                $"{"Ст.откл.",-12} {"Погр.%",-10} {"Оценка"}");
            Sep();

            foreach (int N in nValues)
            {
                double[] res = new double[seriesCount];
                for (int s = 0; s < seriesCount; s++)
                    res[s] = Area_MonteCarlo(N, box.xMin, box.xMax, box.yMin, box.yMax);

                double mean = Avg(res);
                double errPct = Math.Abs(analytical - mean) / analytical * 100;

                Console.WriteLine(
                    $"  {N,-13} {mean,-14:F4} {ArrMin(res),-12:F4} {ArrMax(res),-12:F4} " +
                    $"{Std(res),-12:F4} {errPct,-10:F4} {Quality(errPct)}");
            }
            Sep();
        }

        Console.WriteLine(
            "\n  ВЫВОД:" +
            "\n  1. Чем меньше ограничивающая область — тем выше доля попаданий," +
            "\n     тем ниже дисперсия и выше точность при одном и том же N." +
            "\n  2. Слишком широкая область (S=1600) «тратит» большинство точек впустую." +
            "\n  3. Оптимальная область — минимальный прямоугольник, описывающий фигуру." +
            "\n  4. Рост N улучшает точность как 1/sqrt(N) независимо от области." +
            "\n  5. Стандартное отклонение падает с ростом N: результат стабилизируется.");
    }


    //  ГЛАВНОЕ МЕНЮ

    static void Main()
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;

        while (true)
        {
            Console.Clear();
            Sep('=');
            Console.WriteLine("                            ЛАБОРАТОРНАЯ РАБОТА №1");
            Sep('=');
            Console.WriteLine();
            Console.WriteLine("            1. Аналитическая модель    — дальность полёта тела");
            Console.WriteLine("            2. Имитационная модель     — дальность полёта тела");
            Console.WriteLine("            3. Аналитическая модель    — площадь фигуры");
            Console.WriteLine("            4. Метод Монте-Карло       — площадь фигуры");
            Console.WriteLine("            5. Метод Монте-Карло       — влияние области и N");
            Console.WriteLine("            0. Выход");
            Console.WriteLine();
            Console.Write("  Ваш выбор: ");
            string c = Console.ReadLine()?.Trim() ?? "";
            Console.Clear();

            switch (c)
            {
                case "1": Menu1(); break;
                case "2": Menu2(); break;
                case "3": Menu3(); break;
                case "4": Menu4(); break;
                case "5": Menu5(); break;
                case "0": return;
                default:
                    Console.WriteLine("  Неверный ввод.");
                    break;
            }

            Pause();
        }
    }
}