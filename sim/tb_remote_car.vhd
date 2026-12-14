library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.car_pkg.all;

-- ============================================================================
-- Exhaustive Self-Checking Edge-Case & Error-Injection Testbench
-- Project : CSEN 605 Controlled Remote Car (Project I, Tasks 1-15)
--
-- Includes continuous every-clock safety assertions PLUS 13 test suites:
--   1.  Power-on reset & System OFF priority over movement/police/obstacles
--   2.  ALL 32 combinations of SW[4:0] (all valid commands, conflicts, Stop overrides)
--   3.  ALL 32 IR sensor patterns x ALL 5 commands = 160 directional safety cases
--   4.  Obstacle warning beep wrap-around (Active buzzer mode, 2 full cycles)
--   5.  Obstacle warning tone frequency verification (Passive buzzer mode, 2000 Hz)
--   6.  Police Mode alternating Red/Blue LEDs + Active buzzer 1.0 s siren cadence
--   7.  Police Mode Passive buzzer two-tone frequency verification (650 Hz / 950 Hz)
--   8.  Obstacle priority over Police Mode + safe-direction escape + recovery
--   9.  Mid-operation System OFF override while Police + Obstacle + Forward active
--   10. Mid-operation hardware Reset (KEY0) & clean post-reset recovery
--   11. ESP32-CAM 3-bit remote control: ALL 8 codes (000..111) + IR safety in remote mode
--   12. ESP32 multi-bit skew glitch injection (001 -> brief 101 -> 100) rejected cleanly
--   13. Mode-switch handoff (ESP32 -> Manual switches) clears remote Police latch
-- ============================================================================
entity tb_remote_car is
end entity tb_remote_car;

architecture sim of tb_remote_car is

    -- Scaled clock (20 kHz => 50 us period) so 1 ms = 20 cycles
    constant SIM_CLK_FREQ_HZ : positive := 20_000;
    constant CLK_PERIOD      : time     := 50 us;

    signal clk          : std_logic := '0';
    signal key          : std_logic_vector(1 downto 0) := "11";
    signal sw           : std_logic_vector(9 downto 0) := (others => '0');
    signal ledr         : std_logic_vector(9 downto 0);
    signal hex0         : std_logic_vector(7 downto 0);
    signal hex1         : std_logic_vector(7 downto 0);
    signal hex2         : std_logic_vector(7 downto 0);
    signal hex3         : std_logic_vector(7 downto 0);
    signal hex4         : std_logic_vector(7 downto 0);
    signal hex5         : std_logic_vector(7 downto 0);
    signal motor_in     : std_logic_vector(3 downto 0);
    signal ir_sensors_n : std_logic_vector(4 downto 0) := "11111"; -- Active-LOW ('1' = clear)
    signal led_red      : std_logic;
    signal led_blue     : std_logic;
    signal led_yel      : std_logic;
    signal buzzer       : std_logic;
    signal esp32_cmd    : std_logic_vector(2 downto 0) := "000";

    signal sim_done     : boolean := false;

    -- Helper procedure to wait N rising clock edges + small settle delta
    procedure wait_clks(n : positive) is
    begin
        for i in 1 to n loop
            wait until rising_edge(clk);
        end loop;
        wait for 1 us;
    end procedure wait_clks;

    -- Helper procedure to count rising edges on buzzer over a time window
    procedure count_buzzer_edges(
        constant window_ms : in  positive;
        variable edge_cnt  : out natural
    ) is
        variable prev_b : std_logic := buzzer;
        variable cnt    : natural   := 0;
        variable ticks  : natural   := window_ms * (SIM_CLK_FREQ_HZ / 1000);
    begin
        for i in 1 to ticks loop
            wait until rising_edge(clk);
            wait for 1 us;
            if buzzer = '1' and prev_b = '0' then
                cnt := cnt + 1;
            end if;
            prev_b := buzzer;
        end loop;
        edge_cnt := cnt;
    end procedure count_buzzer_edges;

begin

    -- Clock generator
    clk <= not clk after CLK_PERIOD / 2 when not sim_done else '0';

    -- Device Under Test
    dut : entity work.remote_car_top
        generic map (
            CLK_FREQ_HZ => SIM_CLK_FREQ_HZ
        )
        port map (
            MAX10_CLK1_50 => clk,
            KEY           => key,
            SW            => sw,
            LEDR          => ledr,
            HEX0          => hex0,
            HEX1          => hex1,
            HEX2          => hex2,
            HEX3          => hex3,
            HEX4          => hex4,
            HEX5          => hex5,
            MOTOR_IN      => motor_in,
            IR_SENSORS_N  => ir_sensors_n,
            LED_RED_OUT   => led_red,
            LED_BLUE_OUT  => led_blue,
            LED_YEL_OUT   => led_yel,
            BUZZER_OUT    => buzzer,
            ESP32_CMD     => esp32_cmd
        );

    -- ========================================================================
    -- CONTINUOUS SAFETY MONITOR (Checked on EVERY clock cycle!)
    -- ========================================================================
    safety_monitor : process(clk)
    begin
        if falling_edge(clk) and not sim_done then
            -- 1. Never drive both inputs of an H-bridge channel HIGH simultaneously
            assert not (motor_in(0) = '1' and motor_in(1) = '1')
                report "SAFETY VIOLATION: Left H-bridge IN1=1 & IN2=1 simultaneously!" severity failure;
            assert not (motor_in(2) = '1' and motor_in(3) = '1')
                report "SAFETY VIOLATION: Right H-bridge IN3=1 & IN4=1 simultaneously!" severity failure;

            -- 2. Red and Blue police lights must NEVER be ON simultaneously
            assert not (led_red = '1' and led_blue = '1')
                report "SAFETY VIOLATION: Red and Blue police LEDs both ON simultaneously!" severity failure;

            -- 3. Whenever obstacle warning LED is ON, motors MUST be stopped
            if led_yel = '1' then
                assert motor_in = "0000"
                    report "SAFETY VIOLATION: Motors moving while obstacle blocked!" severity failure;
            end if;

            -- 4. Whenever system ON LED is OFF, ALL actuators & warnings MUST be OFF
            if ledr(9) = '0' then
                assert motor_in = "0000" and led_red = '0' and led_blue = '0' and led_yel = '0' and buzzer = '0'
                    report "SAFETY VIOLATION: Output active while System OFF!" severity failure;
            end if;
        end if;
    end process safety_monitor;

    -- ========================================================================
    -- MAIN EXHAUSTIVE STIMULUS & VERIFICATION PROCESS
    -- ========================================================================
    stim_proc : process
        variable sw_vec      : std_logic_vector(4 downto 0);
        variable ir_vec      : std_logic_vector(4 downto 0);
        variable exp_motor   : std_logic_vector(3 downto 0);
        variable exp_hex0    : std_logic_vector(6 downto 0);
        variable exp_conf    : std_logic;
        variable obs_f       : std_logic;
        variable obs_b       : std_logic;
        variable obs_l       : std_logic;
        variable obs_r       : std_logic;
        variable exp_block   : std_logic;
        variable edges_on    : natural;
        variable edges_off   : natural;
        variable edges_lo    : natural;
        variable edges_hi    : natural;
        variable cmd_idx     : integer;
        variable cmd_bits    : std_logic_vector(4 downto 0);
        variable base_motor  : std_logic_vector(3 downto 0);
        variable base_hex0   : std_logic_vector(6 downto 0);
    begin
        report "=== START: Exhaustive Edge-Case Testbench ===" severity note;

        -- --------------------------------------------------------------------
        -- TEST 1: Power-On Reset & System OFF Priority
        -- --------------------------------------------------------------------
        key          <= "10";          -- Active-LOW reset
        sw           <= "0100000001";  -- OFF, Police=1, Forward=1
        ir_sensors_n <= "00000";       -- All obstacles active
        wait_clks(5);
        key <= "11";
        wait_clks(5);

        assert motor_in = "0000" and led_red = '0' and led_blue = '0' and led_yel = '0' and buzzer = '0' and ledr(7) = '0'
            report "FAIL [Test 1]: All actuators/warnings must be OFF when SW[9]=0" severity failure;
        assert hex5(6 downto 0) = SEG_O and hex4(6 downto 0) = SEG_F and hex3(6 downto 0) = SEG_F
               and hex2(6 downto 0) = SEG_BLANK and hex1(6 downto 0) = SEG_BLANK and hex0(6 downto 0) = SEG_BLANK
            report "FAIL [Test 1]: 7-seg must display 'OFF   '" severity failure;
        report "PASS [Test 1]: Reset & System OFF priority verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 2: Exhaustive ALL 32 Switch Combinations SW[4:0] (Tasks 2, 3, 4)
        -- --------------------------------------------------------------------
        ir_sensors_n <= "11111"; -- All clear
        for i in 0 to 31 loop
            sw_vec := std_logic_vector(to_unsigned(i, 5));
            sw     <= "10000" & sw_vec; -- System ON, Police OFF, Switch mode
            wait_clks(5);

            -- Golden model for SW[4:0]
            exp_conf := '0';
            if sw_vec(4) = '1' then
                exp_motor := "0000";
                exp_hex0  := SEG_S;
            else
                case sw_vec(3 downto 0) is
                    when "0000" => exp_motor := "0000"; exp_hex0 := SEG_S;
                    when "0001" => exp_motor := "1001"; exp_hex0 := SEG_F; -- Calibrated F: IN1=1,IN2=0,IN3=0,IN4=1
                    when "0010" => exp_motor := "0110"; exp_hex0 := SEG_B; -- Calibrated B: IN1=0,IN2=1,IN3=1,IN4=0
                    when "0100" => exp_motor := "0101"; exp_hex0 := SEG_L; -- Calibrated L: IN1=1,IN2=0,IN3=1,IN4=0
                    when "1000" => exp_motor := "1010"; exp_hex0 := SEG_R; -- Calibrated R: IN1=0,IN2=1,IN3=0,IN4=1
                    when others => exp_motor := "0000"; exp_hex0 := SEG_S; exp_conf := '1';
                end case;
            end if;

            assert motor_in = exp_motor
                report "FAIL [Test 2]: Wrong motor output for SW[4:0] index " & integer'image(i) severity failure;
            assert hex0(6 downto 0) = exp_hex0
                report "FAIL [Test 2]: Wrong HEX0 output for SW[4:0] index " & integer'image(i) severity failure;
            assert ledr(5) = exp_conf
                report "FAIL [Test 2]: Wrong conflict flag for SW[4:0] index " & integer'image(i) severity failure;
        end loop;
        report "PASS [Test 2]: All 32 switch combinations (F/B/L/R/S, all 11 conflicts, all 16 Stop overrides) verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 3: Exhaustive ALL 32 IR Patterns x ALL 5 Commands = 160 Cases!
        -- --------------------------------------------------------------------
        for c in 0 to 4 loop
            cmd_idx := c;
            case cmd_idx is
                when 0 => cmd_bits := "00001"; base_motor := "1001"; base_hex0 := SEG_F; -- Forward
                when 1 => cmd_bits := "00010"; base_motor := "0110"; base_hex0 := SEG_B; -- Backward
                when 2 => cmd_bits := "00100"; base_motor := "0101"; base_hex0 := SEG_L; -- Left
                when 3 => cmd_bits := "01000"; base_motor := "1010"; base_hex0 := SEG_R; -- Right
                when others => cmd_bits := "10000"; base_motor := "0000"; base_hex0 := SEG_S; -- Stop
            end case;

            sw <= "10000" & cmd_bits;

            for ir_i in 0 to 31 loop
                ir_vec       := std_logic_vector(to_unsigned(ir_i, 5));
                ir_sensors_n <= ir_vec;
                wait_clks(5);

                -- Flipped sensors: Front=GPIO_5(1), Back=GPIO_4(0) or GPIO_8(4), Left=GPIO_7(3), Right=GPIO_6(2)
                obs_f := not ir_vec(1);
                obs_b := (not ir_vec(0)) or (not ir_vec(4));
                obs_l := not ir_vec(3);
                obs_r := not ir_vec(2);

                case cmd_idx is
                    when 0 => exp_block := obs_f;
                    when 1 => exp_block := obs_b;
                    when 2 => exp_block := obs_l;
                    when 3 => exp_block := obs_r;
                    when others => exp_block := '0';
                end case;

                if exp_block = '1' then
                    assert motor_in = "0000" and led_yel = '1' and ledr(7) = '1'
                        report "FAIL [Test 3]: Blocked direction must stop & warn (cmd=" & integer'image(cmd_idx) & ", ir=" & integer'image(ir_i) & ")" severity failure;
                    assert hex5(6 downto 0) = SEG_O and hex4(6 downto 0) = SEG_B and hex3(6 downto 0) = SEG_S and hex2(6 downto 0) = SEG_T and hex0(6 downto 0) = SEG_S
                        report "FAIL [Test 3]: Blocked 7-seg must show ObSt S" severity failure;
                else
                    assert motor_in = base_motor and led_yel = '0' and ledr(7) = '0'
                        report "FAIL [Test 3]: Safe direction must execute without obstacle alarm (cmd=" & integer'image(cmd_idx) & ", ir=" & integer'image(ir_i) & ")" severity failure;
                    assert hex0(6 downto 0) = base_hex0
                        report "FAIL [Test 3]: Safe direction HEX0 mismatch" severity failure;
                end if;
            end loop;
        end loop;
        report "PASS [Test 3]: All 160 directional obstacle x command cases verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 4: Obstacle Beep Wrap-Around (Active Buzzer Mode, SW[6]='0')
        -- --------------------------------------------------------------------
        sw           <= "1000000001"; -- ON, Normal, Switch, Active Buzzer, Forward
        ir_sensors_n <= "11111";
        wait_clks(5);
        ir_sensors_n <= "11101";      -- Trigger Front obstacle (GPIO_5 = bit 1)
        wait_clks(5);

        -- Check 2 complete 200 ms cycles (ON: 0..99ms, OFF: 100..199ms, ON: 200..299ms, OFF: 300..399ms)
        wait for 50 ms;
        assert buzzer = '1' report "FAIL [Test 4]: Cycle 1 ON expected" severity failure;
        wait for 100 ms; -- ~150 ms
        assert buzzer = '0' report "FAIL [Test 4]: Cycle 1 OFF expected" severity failure;
        wait for 100 ms; -- ~250 ms
        assert buzzer = '1' report "FAIL [Test 4]: Cycle 2 ON wrap expected" severity failure;
        wait for 100 ms; -- ~350 ms
        assert buzzer = '0' report "FAIL [Test 4]: Cycle 2 OFF wrap expected" severity failure;
        report "PASS [Test 4]: Active obstacle beep wrap-around verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 5: Obstacle Beep Frequency Check (Passive Buzzer Mode, SW[6]='1')
        -- --------------------------------------------------------------------
        ir_sensors_n <= "11111";
        sw           <= "1001000001"; -- Passive buzzer mode (SW6=1), Forward
        wait for 2 ms;                -- Let obs_beep_ms reset to 0 cleanly
        ir_sensors_n <= "11101";      -- Trigger Front obstacle (GPIO_5 = bit 1)
        wait_clks(5);

        -- First 90 ms is inside 0..99 ms ON window -> 2000 Hz => ~180 rising edges
        count_buzzer_edges(90, edges_on);
        assert edges_on >= 170 and edges_on <= 190
            report "FAIL [Test 5]: Expected ~180 pulses (2000 Hz) in passive obstacle ON window, got " & integer'image(edges_on) severity failure;

        -- Skip boundary and check 80 ms inside 100..199 ms OFF window -> 0 rising edges
        wait for 20 ms;
        count_buzzer_edges(80, edges_off);
        assert edges_off = 0
            report "FAIL [Test 5]: Expected 0 pulses in passive obstacle OFF window, got " & integer'image(edges_off) severity failure;
        report "PASS [Test 5]: Passive obstacle 2000 Hz gated beep verified (" & integer'image(edges_on) & " pulses ON / 0 OFF)" severity note;

        -- --------------------------------------------------------------------
        -- TEST 6: Police Mode Full 1.0 s Cadence & Alternating Lights (Active Mode)
        -- --------------------------------------------------------------------
        ir_sensors_n <= "11111";
        sw           <= "1000000001"; -- Police OFF first to reset timers
        wait for 2 ms;
        sw           <= "1100000001"; -- ON, Police=1, Active Buzzer, Forward
        wait_clks(5);

        assert motor_in = "1001" and hex5(6 downto 0) = SEG_P and hex4(6 downto 0) = SEG_O and hex3(6 downto 0) = SEG_L and hex0(6 downto 0) = SEG_F
            report "FAIL [Test 6]: Police Forward drive & POL F display mismatch" severity failure;

        -- Sample every cadence segment over 1.05 s
        wait for 60 ms;  -- t ~ 60 ms: Red=1, Blue=0, Chirp 1 ON (0..124)
        assert led_red = '1' and led_blue = '0' and buzzer = '1' report "FAIL [Test 6]: 60 ms mismatch" severity failure;
        wait for 100 ms; -- t ~ 160 ms: Red=1, Blue=0, Gap 1 OFF (125..199)
        assert led_red = '1' and led_blue = '0' and buzzer = '0' report "FAIL [Test 6]: 160 ms mismatch" severity failure;
        wait for 110 ms; -- t ~ 270 ms: Red=0, Blue=1, Chirp 2 ON (200..324)
        assert led_red = '0' and led_blue = '1' and buzzer = '1' report "FAIL [Test 6]: 270 ms mismatch" severity failure;
        wait for 130 ms; -- t ~ 400 ms: Red=0, Blue=1, Gap 2 OFF (325..499)
        assert led_red = '0' and led_blue = '1' and buzzer = '0' report "FAIL [Test 6]: 400 ms mismatch" severity failure;
        wait for 200 ms; -- t ~ 600 ms: Red=1, Blue=0, Whoop ON (500..849)
        assert led_red = '1' and led_blue = '0' and buzzer = '1' report "FAIL [Test 6]: 600 ms mismatch" severity failure;
        wait for 200 ms; -- t ~ 800 ms: Red=0, Blue=1, Whoop ON (500..849)
        assert led_red = '0' and led_blue = '1' and buzzer = '1' report "FAIL [Test 6]: 800 ms mismatch" severity failure;
        wait for 120 ms; -- t ~ 920 ms: Red=0, Blue=1, Gap 3 OFF (850..999)
        assert led_red = '0' and led_blue = '1' and buzzer = '0' report "FAIL [Test 6]: 920 ms mismatch" severity failure;
        wait for 120 ms; -- t ~ 1040 ms: Wrapped! Red=1, Blue=0, Chirp 1 ON
        assert led_red = '1' and led_blue = '0' and buzzer = '1' report "FAIL [Test 6]: 1040 ms wrap mismatch" severity failure;
        report "PASS [Test 6]: Full 1.0 s Police cadence & alternating Red/Blue wrap verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 7: Police Mode Passive Two-Tone Siren (650 Hz vs 950 Hz)
        -- --------------------------------------------------------------------
        sw <= "1001000001"; -- Reset police timers
        wait for 2 ms;
        sw <= "1101000001"; -- ON, Police=1, Passive Buzzer (SW6=1), Forward
        wait_clks(5);

        -- Measure 300 ms inside 0..349 ms low tone (~650 Hz -> ~195-205 edges at 20 kHz / 30 = 666.7 Hz)
        count_buzzer_edges(300, edges_lo);
        wait for 60 ms; -- Cross into 350..699 ms high tone
        -- Measure 300 ms inside high tone (~950 Hz -> ~290-310 edges at 20 kHz / 20 = 1000 Hz)
        count_buzzer_edges(300, edges_hi);

        assert edges_lo >= 180 and edges_lo <= 215
            report "FAIL [Test 7]: Passive police low tone count out of range: " & integer'image(edges_lo) severity failure;
        assert edges_hi >= 280 and edges_hi <= 315 and edges_hi > edges_lo + 70
            report "FAIL [Test 7]: Passive police high tone count out of range: " & integer'image(edges_hi) severity failure;
        report "PASS [Test 7]: Passive two-tone Police siren verified (low=" & integer'image(edges_lo) & " vs high=" & integer'image(edges_hi) & " edges/300ms)" severity note;

        -- --------------------------------------------------------------------
        -- TEST 8: Obstacle Priority Over Police Mode + Safe-Direction Escape
        -- --------------------------------------------------------------------
        sw           <= "1100000001"; -- ON, Police=1, Active Buzzer, Forward
        ir_sensors_n <= "11101";      -- Front blocked while in Police Mode! (GPIO_5 = bit 1)
        wait_clks(6);

        assert motor_in = "0000" and led_yel = '1' and ledr(7) = '1' and ledr(8) = '1'
            report "FAIL [Test 8a]: Obstacle MUST stop car even in Police Mode" severity failure;
        assert hex5(6 downto 0) = SEG_O and hex4(6 downto 0) = SEG_B and hex1(6 downto 0) = SEG_P and hex0(6 downto 0) = SEG_S
            report "FAIL [Test 8a]: 7-seg must show ObStPS" severity failure;

        -- Escape safely Backward while Front is STILL blocked & Police Mode ON
        sw <= "1100000010"; -- Backward
        wait_clks(6);
        assert motor_in = "0110" and led_yel = '0' and ledr(7) = '0' and ledr(8) = '1'
            report "FAIL [Test 8b]: Safe Backward escape must work during Police Mode" severity failure;
        assert hex5(6 downto 0) = SEG_P and hex0(6 downto 0) = SEG_B
            report "FAIL [Test 8b]: 7-seg must show POL  b" severity failure;

        -- Clear obstacle and resume Forward
        ir_sensors_n <= "11111";
        sw           <= "1100000001";
        wait_clks(6);
        assert motor_in = "1001" and led_yel = '0' and ledr(8) = '1'
            report "FAIL [Test 8c]: Forward must resume once obstacle clears" severity failure;
        report "PASS [Test 8]: Obstacle priority over Police Mode & safe-direction escape verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 9: Mid-Operation System OFF Override (All Active -> OFF)
        -- --------------------------------------------------------------------
        ir_sensors_n <= "11101";      -- Front blocked + Police ON + Forward
        sw           <= "1100000001";
        wait_clks(6);
        assert led_yel = '1' and ledr(7) = '1' report "FAIL [Test 9]: Precondition failed" severity failure;

        sw <= "0100000001"; -- Turn SW[9] OFF immediately
        wait_clks(4);
        assert motor_in = "0000" and led_red = '0' and led_blue = '0' and led_yel = '0' and buzzer = '0' and ledr(7) = '0' and ledr(8) = '0'
            report "FAIL [Test 9]: System OFF must kill all outputs cleanly" severity failure;
        report "PASS [Test 9]: Mid-operation System OFF override verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 10: Mid-Operation Hardware Reset (KEY0) & Recovery
        -- --------------------------------------------------------------------
        ir_sensors_n <= "11111";
        sw           <= "1100000001"; -- ON, Police, Forward
        wait_clks(6);
        assert motor_in = "1001" and ledr(8) = '1' report "FAIL [Test 10]: Precondition failed" severity failure;

        key <= "10"; -- Press KEY[0] reset
        wait_clks(4);
        assert motor_in = "0000" and led_red = '0' and led_blue = '0' and buzzer = '0' and hex5(6 downto 0) = SEG_O
            report "FAIL [Test 10]: Reset must halt all outputs and show OFF" severity failure;

        key <= "11"; -- Release KEY[0]
        wait_clks(6);
        assert motor_in = "1001" and ledr(8) = '1' and hex5(6 downto 0) = SEG_P and hex0(6 downto 0) = SEG_F
            report "FAIL [Test 10]: Must recover cleanly after Reset release" severity failure;
        report "PASS [Test 10]: Mid-operation Reset & recovery verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 11: ESP32-CAM 3-Bit Remote Control (All 8 Codes + IR Safety)
        -- --------------------------------------------------------------------
        sw        <= "1010000000"; -- ON, Police_SW=0, Remote_Sel=1
        esp32_cmd <= "000";
        wait for 2 ms;
        assert motor_in = "0000" and hex0(6 downto 0) = SEG_S report "FAIL [Test 11]: ESP32 000" severity failure;

        esp32_cmd <= "001"; wait for 2 ms; -- Forward
        assert motor_in = "1001" and hex0(6 downto 0) = SEG_F report "FAIL [Test 11]: ESP32 001" severity failure;

        -- Verify IR obstacle blocks ESP32 Forward too!
        ir_sensors_n <= "11101"; -- Front blocked (GPIO_5)
        wait_clks(6);
        assert motor_in = "0000" and led_yel = '1' report "FAIL [Test 11]: IR must block ESP32 Forward" severity failure;
        ir_sensors_n <= "11111";
        wait_clks(6);
        assert motor_in = "1001" and led_yel = '0' report "FAIL [Test 11]: ESP32 Forward must resume" severity failure;

        esp32_cmd <= "010"; wait for 2 ms; -- Backward
        assert motor_in = "0110" and hex0(6 downto 0) = SEG_B report "FAIL [Test 11]: ESP32 010" severity failure;

        esp32_cmd <= "011"; wait for 2 ms; -- Left
        assert motor_in = "0101" and hex0(6 downto 0) = SEG_L report "FAIL [Test 11]: ESP32 011" severity failure;

        esp32_cmd <= "100"; wait for 2 ms; -- Right
        assert motor_in = "1010" and hex0(6 downto 0) = SEG_R report "FAIL [Test 11]: ESP32 100" severity failure;

        esp32_cmd <= "110"; wait for 2 ms; -- Reserved -> Stop
        assert motor_in = "0000" and hex0(6 downto 0) = SEG_S report "FAIL [Test 11]: ESP32 110" severity failure;

        esp32_cmd <= "111"; wait for 2 ms; -- Reserved -> Stop
        assert motor_in = "0000" and hex0(6 downto 0) = SEG_S report "FAIL [Test 11]: ESP32 111" severity failure;

        esp32_cmd <= "101"; wait for 2 ms; -- Police toggle ON
        assert motor_in = "0000" and ledr(8) = '1' report "FAIL [Test 11]: ESP32 101 toggle ON" severity failure;

        esp32_cmd <= "001"; wait for 2 ms; -- Drive Forward with Police latched ON
        assert motor_in = "1001" and ledr(8) = '1' report "FAIL [Test 11]: ESP32 drive with Police ON" severity failure;

        esp32_cmd <= "101"; wait for 2 ms; -- Police toggle OFF
        assert ledr(8) = '0' report "FAIL [Test 11]: ESP32 101 toggle OFF" severity failure;
        report "PASS [Test 11]: All 8 ESP32-CAM codes + IR safety in remote mode verified" severity note;

        -- --------------------------------------------------------------------
        -- TEST 12: ESP32 Multi-Bit Skew Glitch Injection (001 -> 101 -> 100)
        -- --------------------------------------------------------------------
        esp32_cmd <= "001"; -- Stable Forward, Police OFF
        wait for 2 ms;
        assert motor_in = "1001" and ledr(8) = '0' report "FAIL [Test 12]: Precondition failed" severity failure;

        -- Inject 300 us transient "101" skew glitch (shorter than 1 ms filter)
        esp32_cmd <= "101";
        wait for 300 us;
        esp32_cmd <= "100"; -- Settle on Right
        wait for 2 ms;

        assert ledr(8) = '0'
            report "FAIL [Test 12]: Brief '101' multi-bit skew glitch MUST NOT toggle Police Mode!" severity failure;
        assert motor_in = "1010" and hex0(6 downto 0) = SEG_R
            report "FAIL [Test 12]: Should cleanly settle on Right after skew glitch" severity failure;
        report "PASS [Test 12]: ESP32 multi-bit skew glitch rejected cleanly" severity note;

        -- --------------------------------------------------------------------
        -- TEST 13: Mode-Switch Handoff (ESP32 Police ON -> Manual Switches)
        -- --------------------------------------------------------------------
        esp32_cmd <= "101"; -- Toggle remote Police Mode ON
        wait for 2 ms;
        assert ledr(8) = '1' report "FAIL [Test 13]: Remote Police toggle precondition failed" severity failure;

        -- Flip SW[7] from 1 (ESP32) to 0 (Manual switches) with SW[8]=0 (Police OFF) & SW[0]=1 (Forward)
        sw <= "1000000001";
        wait_clks(6);
        assert ledr(8) = '0' and motor_in = "1001" and hex5(6 downto 0) = SEG_BLANK and hex0(6 downto 0) = SEG_F
            report "FAIL [Test 13]: Switching to manual mode MUST clear remote Police latch!" severity failure;
        report "PASS [Test 13]: Mode-switch handoff cleared remote Police latch cleanly" severity note;

        report "=== ALL 13 EXHAUSTIVE EDGE-CASE TEST SUITES PASSED (0 ERRORS) ===" severity note;
        sim_done <= true;
        wait;
    end process stim_proc;

end architecture sim;
