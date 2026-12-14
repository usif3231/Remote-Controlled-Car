library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Digital Timing Generator for Police Lights, Obstacle Warning LED, and Buzzer Patterns
-- (Project I, Tasks 6b, 6c, 9a, 9b, 11, 13)
--
-- Supports BOTH active and passive 5V buzzers at runtime via passive_buzzer_mode:
--   passive_buzzer_mode = '0' (Active 5V buzzer, default):
--     * Obstacle warning : 5 Hz rapid pulsed beep (100 ms ON / 100 ms OFF)
--     * Police siren     : Recognizable 1.0 s rhythm (double-chirp + long whoop)
--   passive_buzzer_mode = '1' (Passive buzzer):
--     * Obstacle warning : 2000 Hz tone gated at 100 ms ON / 100 ms OFF
--     * Police siren     : Two-tone "wee-woo" alternating 650 Hz (350 ms) / 950 Hz (350 ms)
--
-- Priority on buzzer: OFF > Obstacle Warning > Police Siren
entity warning_generator is
    generic (
        CLK_FREQ_HZ : positive := 50_000_000
    );
    port (
        clk                 : in  std_logic;
        rst_n               : in  std_logic;
        sys_on              : in  std_logic;
        obs_blocked         : in  std_logic;
        police_active       : in  std_logic;
        passive_buzzer_mode : in  std_logic; -- '0' = Active buzzer, '1' = Passive buzzer
        led_red             : out std_logic; -- GPIO_10 (Police red)
        led_blue            : out std_logic; -- GPIO_11 (Police blue)
        led_yellow          : out std_logic; -- GPIO_12 (Obstacle warning)
        buzzer_out          : out std_logic  -- GPIO_13 (NPN transistor base -> Buzzer)
    );
end entity warning_generator;

architecture rtl of warning_generator is
    -- 1 ms tick generator (scales cleanly for fast ModelSim simulation when CLK_FREQ_HZ is reduced)
    constant TICKS_PER_MS : positive := CLK_FREQ_HZ / 1000;

    -- Half-period counts for passive buzzer tones
    constant HALF_2000HZ : positive := CLK_FREQ_HZ / 4000; -- 2000 Hz obstacle beep
    constant HALF_650HZ  : positive := CLK_FREQ_HZ / 1300; -- 650 Hz police low tone
    constant HALF_950HZ  : positive := CLK_FREQ_HZ / 1900; -- 950 Hz police high tone

    signal ms_prescaler   : integer range 0 to TICKS_PER_MS - 1 := 0;
    signal ms_tick        : std_logic := '0';

    -- Pattern millisecond counters
    signal police_led_ms  : integer range 0 to 499 := 0; -- 500 ms full cycle (250 ms Red / 250 ms Blue)
    signal obs_beep_ms    : integer range 0 to 199 := 0; -- 200 ms full cycle (100 ms ON / 100 ms OFF)
    signal police_snd_ms  : integer range 0 to 999 := 0; -- 1000 ms police cadence cycle
    signal police_tone_ms : integer range 0 to 699 := 0; -- 700 ms two-tone siren cycle (350 ms low / 350 ms high)

    -- Square-wave generators for passive buzzer mode
    signal cnt_2000hz     : integer range 0 to HALF_2000HZ - 1 := 0;
    signal sq_2000hz      : std_logic := '0';

    signal cnt_650hz      : integer range 0 to HALF_650HZ - 1 := 0;
    signal sq_650hz       : std_logic := '0';

    signal cnt_950hz      : integer range 0 to HALF_950HZ - 1 := 0;
    signal sq_950hz       : std_logic := '0';

    signal obs_gate       : std_logic := '0';
    signal police_gate    : std_logic := '0';
    signal police_hi_sel  : std_logic := '0';
begin

    -- 1 ms tick prescaler
    process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' or sys_on = '0' then
                ms_prescaler <= 0;
                ms_tick      <= '0';
            else
                if ms_prescaler = TICKS_PER_MS - 1 then
                    ms_prescaler <= 0;
                    ms_tick      <= '1';
                else
                    ms_prescaler <= ms_prescaler + 1;
                    ms_tick      <= '0';
                end if;
            end if;
        end if;
    end process;

    -- Timing pattern counters (driven by 1 ms tick)
    process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' or sys_on = '0' then
                police_led_ms  <= 0;
                obs_beep_ms    <= 0;
                police_snd_ms  <= 0;
                police_tone_ms <= 0;
            elsif ms_tick = '1' then
                -- Police alternating lights timer (500 ms period)
                if police_active = '1' then
                    if police_led_ms = 499 then
                        police_led_ms <= 0;
                    else
                        police_led_ms <= police_led_ms + 1;
                    end if;
                else
                    police_led_ms <= 0;
                end if;

                -- Obstacle warning beep timer (200 ms period)
                if obs_blocked = '1' then
                    if obs_beep_ms = 199 then
                        obs_beep_ms <= 0;
                    else
                        obs_beep_ms <= obs_beep_ms + 1;
                    end if;
                else
                    obs_beep_ms <= 0;
                end if;

                -- Police sound timers (active cadence + passive two-tone)
                if police_active = '1' then
                    if police_snd_ms = 999 then
                        police_snd_ms <= 0;
                    else
                        police_snd_ms <= police_snd_ms + 1;
                    end if;

                    if police_tone_ms = 699 then
                        police_tone_ms <= 0;
                    else
                        police_tone_ms <= police_tone_ms + 1;
                    end if;
                else
                    police_snd_ms  <= 0;
                    police_tone_ms <= 0;
                end if;
            end if;
        end if;
    end process;

    -- Square-wave frequency generators (for passive buzzer mode)
    process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' or sys_on = '0' then
                cnt_2000hz <= 0;
                sq_2000hz  <= '0';
                cnt_650hz  <= 0;
                sq_650hz   <= '0';
                cnt_950hz  <= 0;
                sq_950hz   <= '0';
            else
                if cnt_2000hz = HALF_2000HZ - 1 then
                    cnt_2000hz <= 0;
                    sq_2000hz  <= not sq_2000hz;
                else
                    cnt_2000hz <= cnt_2000hz + 1;
                end if;

                if cnt_650hz = HALF_650HZ - 1 then
                    cnt_650hz <= 0;
                    sq_650hz  <= not sq_650hz;
                else
                    cnt_650hz <= cnt_650hz + 1;
                end if;

                if cnt_950hz = HALF_950HZ - 1 then
                    cnt_950hz <= 0;
                    sq_950hz  <= not sq_950hz;
                else
                    cnt_950hz <= cnt_950hz + 1;
                end if;
            end if;
        end if;
    end process;

    -- Obstacle beep gate: 100 ms ON, 100 ms OFF
    obs_gate <= '1' when obs_beep_ms < 100 else '0';

    -- Active-buzzer police siren cadence (1.0 s):
    --   0..124 ms   : ON  (chirp 1)
    --   125..199 ms : OFF
    --   200..324 ms : ON  (chirp 2)
    --   325..499 ms : OFF
    --   500..849 ms : ON  (long whoop)
    --   850..999 ms : OFF
    police_gate <= '1' when (police_snd_ms < 125) or
                            (police_snd_ms >= 200 and police_snd_ms < 325) or
                            (police_snd_ms >= 500 and police_snd_ms < 850)
                   else '0';

    -- Passive-buzzer police two-tone selector (350 ms low 650 Hz / 350 ms high 950 Hz)
    police_hi_sel <= '1' when police_tone_ms >= 350 else '0';

    -- LED Outputs
    led_red    <= '1' when (sys_on = '1' and police_active = '1' and police_led_ms < 250)  else '0';
    led_blue   <= '1' when (sys_on = '1' and police_active = '1' and police_led_ms >= 250) else '0';
    led_yellow <= '1' when (sys_on = '1' and obs_blocked = '1')                            else '0';

    -- Buzzer Output (Priority: OFF > Obstacle Warning > Police Mode)
    process(sys_on, obs_blocked, police_active, passive_buzzer_mode,
            obs_gate, police_gate, police_hi_sel, sq_2000hz, sq_650hz, sq_950hz)
    begin
        if sys_on = '0' then
            buzzer_out <= '0';
        elsif obs_blocked = '1' then
            if passive_buzzer_mode = '0' then
                buzzer_out <= obs_gate;
            else
                buzzer_out <= obs_gate and sq_2000hz;
            end if;
        elsif police_active = '1' then
            if passive_buzzer_mode = '0' then
                buzzer_out <= police_gate;
            else
                if police_hi_sel = '1' then
                    buzzer_out <= sq_950hz;
                else
                    buzzer_out <= sq_650hz;
                end if;
            end if;
        else
            buzzer_out <= '0';
        end if;
    end process;

end architecture rtl;
