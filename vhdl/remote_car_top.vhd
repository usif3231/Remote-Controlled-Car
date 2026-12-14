library ieee;
use ieee.std_logic_1164.all;
use work.car_pkg.all;

-- ============================================================================
-- Top-Level Entity: CSEN 605 Controlled Remote Car (Terasic DE10-Lite FPGA)
-- Matches wiring blueprint in dsd.pdf and Project I requirements in project.pdf
--
-- DE10-Lite Onboard Controls:
--   SW(9)   : System ON/OFF ('1'=ON, '0'=OFF) -- Highest priority
--   SW(8)   : Police/Emergency Mode ('1'=ON, '0'=OFF)
--   SW(7)   : Control Source ('0'=DE10-Lite Switches, '1'=ESP32-CAM 3-bit Remote)
--   SW(6)   : Buzzer Type ('0'=Active 5V buzzer [default], '1'=Passive buzzer)
--   SW(5)   : Reserved (unused)
--   SW(4)   : Stop (S) command
--   SW(3)   : Right (R) command
--   SW(2)   : Left (L) command
--   SW(1)   : Backward (B) command
--   SW(0)   : Forward (F) command
--   KEY(0)  : Active-LOW Reset pushbutton
--
-- External GPIO Header (JP1) Mapping per dsd.pdf:
--   GPIO(0)  -> L298N IN1 (OUT)
--   GPIO(1)  -> L298N IN2 (OUT)
--   GPIO(2)  -> L298N IN3 (OUT)
--   GPIO(3)  -> L298N IN4 (OUT)
--   GPIO(4)  <- IR Back 1  (IN, active-LOW, flipped from Front 1)
--   GPIO(5)  <- IR Front   (IN, active-LOW, flipped from Back)
--   GPIO(6)  <- IR Right   (IN, active-LOW, flipped from Left)
--   GPIO(7)  <- IR Left    (IN, active-LOW, flipped from Right)
--   GPIO(8)  <- IR Back 2  (IN, active-LOW, spare, weak pull-up enabled)
--   GPIO(10) -> Red Police LED via 220 ohm (OUT)
--   GPIO(11) -> Blue Police LED via 220 ohm (OUT)
--   GPIO(12) -> Yellow Obstacle Warning LED via 220 ohm (OUT)
--   GPIO(13) -> Buzzer + direct (OUT, max current strength in Quartus; Buzzer - -> GND)
--   GPIO(14) <- ESP32-CAM IO12 (Command bit 0, IN, NO pull-up!)
--   GPIO(15) <- ESP32-CAM IO13 (Command bit 1, IN)
--   GPIO(16) <- ESP32-CAM IO14 (Command bit 2, IN)
-- ============================================================================
entity remote_car_top is
    generic (
        CLK_FREQ_HZ : positive := 50_000_000
    );
    port (
        MAX10_CLK1_50 : in  std_logic;
        KEY           : in  std_logic_vector(1 downto 0);
        SW            : in  std_logic_vector(9 downto 0);
        LEDR          : out std_logic_vector(9 downto 0);
        HEX0          : out std_logic_vector(7 downto 0);
        HEX1          : out std_logic_vector(7 downto 0);
        HEX2          : out std_logic_vector(7 downto 0);
        HEX3          : out std_logic_vector(7 downto 0);
        HEX4          : out std_logic_vector(7 downto 0);
        HEX5          : out std_logic_vector(7 downto 0);

        -- Split GPIO directions cleanly so synthesis & ModelSim have zero bidirectional bus hazards
        -- Pin locations in remote_car.qsf map each port to the exact DE10-Lite GPIO_x pin
        MOTOR_IN      : out std_logic_vector(3 downto 0); -- GPIO_0..GPIO_3 -> L298N IN1..IN4
        IR_SENSORS_N  : in  std_logic_vector(4 downto 0); -- GPIO_4..GPIO_8 <- IR Front1, Back, Left, Right, Front2 (active-LOW)
        LED_RED_OUT   : out std_logic;                    -- GPIO_10 -> Red Police LED
        LED_BLUE_OUT  : out std_logic;                    -- GPIO_11 -> Blue Police LED
        LED_YEL_OUT   : out std_logic;                    -- GPIO_12 -> Yellow Obstacle LED
        BUZZER_OUT    : out std_logic;                    -- GPIO_13 -> Buzzer + direct (max current strength)
        ESP32_CMD     : in  std_logic_vector(2 downto 0)  -- GPIO_14..GPIO_16 <- ESP32 IO12, IO13, IO14
    );
end entity remote_car_top;

architecture structural of remote_car_top is

    signal rst_n             : std_logic;

    -- Synchronized inputs
    signal sw_sync           : std_logic_vector(9 downto 0);
    signal ir_n_sync         : std_logic_vector(4 downto 0);
    signal esp32_sync        : std_logic_vector(2 downto 0);

    -- Decoded control signals
    signal sys_on            : std_logic;
    signal sw_police_en      : std_logic;
    signal remote_sel        : std_logic;
    signal passive_buz_mode  : std_logic;
    signal remote_police_en  : std_logic;
    signal police_req        : std_logic;
    signal req_cmd           : cmd_t;
    signal conflict_flag     : std_logic;

    -- Active-HIGH obstacle signals
    signal obs_back1         : std_logic;
    signal obs_back2         : std_logic;
    signal obs_front         : std_logic;
    signal obs_back          : std_logic;
    signal obs_left          : std_logic;
    signal obs_right         : std_logic;

    -- FSM outputs
    signal current_state     : sys_state_t;
    signal safe_cmd          : cmd_t;
    signal obs_blocked       : std_logic;
    signal police_active     : std_logic;

begin

    rst_n <= KEY(0);

    -- 1. Input synchronizers
    u_sync_sw : entity work.input_synchronizer
        generic map (
            WIDTH    => 10,
            INIT_VAL => '0'
        )
        port map (
            clk      => MAX10_CLK1_50,
            rst_n    => rst_n,
            async_in => SW,
            sync_out => sw_sync
        );

    -- IR sensors are active-LOW, so initialize synchronizer to '1' (no obstacle)
    u_sync_ir : entity work.input_synchronizer
        generic map (
            WIDTH    => 5,
            INIT_VAL => '1'
        )
        port map (
            clk      => MAX10_CLK1_50,
            rst_n    => rst_n,
            async_in => IR_SENSORS_N,
            sync_out => ir_n_sync
        );

    u_sync_esp : entity work.input_synchronizer
        generic map (
            WIDTH    => 3,
            INIT_VAL => '0'
        )
        port map (
            clk      => MAX10_CLK1_50,
            rst_n    => rst_n,
            async_in => ESP32_CMD,
            sync_out => esp32_sync
        );

    sys_on           <= sw_sync(9);
    sw_police_en     <= sw_sync(8);
    remote_sel       <= sw_sync(7);
    passive_buz_mode <= sw_sync(6);

    -- Convert active-LOW IR sensor readings to active-HIGH obstacle flags
    -- Flipped orientation per hardware test: Front <-> Back, Left <-> Right
    obs_back1  <= not ir_n_sync(0); -- GPIO_4 (physical Back 1)
    obs_front  <= not ir_n_sync(1); -- GPIO_5 (physical Front)
    obs_right  <= not ir_n_sync(2); -- GPIO_6 (physical Right)
    obs_left   <= not ir_n_sync(3); -- GPIO_7 (physical Left)
    obs_back2  <= not ir_n_sync(4); -- GPIO_8 (physical Back 2 spare)
    obs_back   <= obs_back1 or obs_back2;

    -- 2. Command Decoder (Switches or ESP32-CAM)
    u_cmd_dec : entity work.command_decoder
        generic map (
            CLK_FREQ_HZ => CLK_FREQ_HZ
        )
        port map (
            clk               => MAX10_CLK1_50,
            rst_n             => rst_n,
            sys_on            => sys_on,
            remote_sel        => remote_sel,
            sw_cmd            => sw_sync(4 downto 0),
            remote_code       => esp32_sync,
            cmd_out           => req_cmd,
            conflict_detected => conflict_flag,
            remote_police_en  => remote_police_en
        );

    police_req <= sw_police_en or remote_police_en;

    -- 3. Main Priority FSM Controller
    u_fsm : entity work.car_controller_fsm
        port map (
            clk           => MAX10_CLK1_50,
            rst_n         => rst_n,
            sys_on        => sys_on,
            police_en     => police_req,
            req_cmd       => req_cmd,
            obs_front     => obs_front,
            obs_back      => obs_back,
            obs_left      => obs_left,
            obs_right     => obs_right,
            state_out     => current_state,
            safe_cmd      => safe_cmd,
            obs_blocked   => obs_blocked,
            police_active => police_active
        );

    -- 4. L298N Motor Driver
    u_motor : entity work.motor_driver
        port map (
            safe_cmd => safe_cmd,
            in1      => MOTOR_IN(0), -- GPIO_0
            in2      => MOTOR_IN(1), -- GPIO_1
            in3      => MOTOR_IN(2), -- GPIO_2
            in4      => MOTOR_IN(3)  -- GPIO_3
        );

    -- 5. Warning Lights & Digital Timing Sound Generator
    u_warn : entity work.warning_generator
        generic map (
            CLK_FREQ_HZ => CLK_FREQ_HZ
        )
        port map (
            clk                 => MAX10_CLK1_50,
            rst_n               => rst_n,
            sys_on              => sys_on,
            obs_blocked         => obs_blocked,
            police_active       => police_active,
            passive_buzzer_mode => passive_buz_mode,
            led_red             => LED_RED_OUT,  -- GPIO_10
            led_blue            => LED_BLUE_OUT, -- GPIO_11
            led_yellow          => LED_YEL_OUT,  -- GPIO_12
            buzzer_out          => BUZZER_OUT    -- GPIO_13
        );

    -- 6. 7-Segment Display Driver (HEX5..HEX0)
    u_hex : entity work.seven_seg_driver
        port map (
            state_in      => current_state,
            safe_cmd      => safe_cmd,
            police_active => police_active,
            hex5          => HEX5,
            hex4          => HEX4,
            hex3          => HEX3,
            hex2          => HEX2,
            hex1          => HEX1,
            hex0          => HEX0
        );

    -- 7. Onboard Diagnostic LEDs (DE10-Lite LEDR[9:0])
    LEDR(9) <= sys_on;
    LEDR(8) <= police_active;
    LEDR(7) <= obs_blocked;
    LEDR(6) <= remote_sel;
    LEDR(5) <= conflict_flag;
    LEDR(4) <= obs_back2;
    LEDR(3) <= obs_right;
    LEDR(2) <= obs_left;
    LEDR(1) <= obs_back1;
    LEDR(0) <= obs_front;

end architecture structural;
