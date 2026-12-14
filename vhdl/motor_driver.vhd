library ieee;
use ieee.std_logic_1164.all;
use work.car_pkg.all;

-- L298N Motor Driver Output Stage
-- Calibrated to physical car wiring (verified on hardware):
--   Forward  : IN1=1, IN2=0, IN3=0, IN4=1  (motor_in = "1001")
--   Backward : IN1=0, IN2=1, IN3=1, IN4=0  (motor_in = "0110")
--   Left     : IN1=1, IN2=0, IN3=1, IN4=0  (motor_in = "0101")
--   Right    : IN1=0, IN2=1, IN3=0, IN4=1  (motor_in = "1010")
--   Stop     : IN1=0, IN2=0, IN3=0, IN4=0  (motor_in = "0000")
entity motor_driver is
    port (
        safe_cmd : in  cmd_t;
        in1      : out std_logic; -- GPIO_0
        in2      : out std_logic; -- GPIO_1
        in3      : out std_logic; -- GPIO_2
        in4      : out std_logic  -- GPIO_3
    );
end entity motor_driver;

architecture rtl of motor_driver is
begin

    process(safe_cmd)
    begin
        case safe_cmd is
            when CMD_FORWARD =>
                in1 <= '1';
                in2 <= '0';
                in3 <= '0';
                in4 <= '1';

            when CMD_BACKWARD =>
                in1 <= '0';
                in2 <= '1';
                in3 <= '1';
                in4 <= '0';

            when CMD_LEFT =>
                in1 <= '1';
                in2 <= '0';
                in3 <= '1';
                in4 <= '0';

            when CMD_RIGHT =>
                in1 <= '0';
                in2 <= '1';
                in3 <= '0';
                in4 <= '1';

            when CMD_STOP =>
                in1 <= '0';
                in2 <= '0';
                in3 <= '0';
                in4 <= '0';
        end case;
    end process;

end architecture rtl;
