library ieee;
use ieee.std_logic_1164.all;
use work.car_pkg.all;

-- Drives the 6 active-LOW 7-segment displays (HEX5..HEX0) on the DE10-Lite board
-- (Project I, Task 12):
--   ST_OFF          : "OFF   "
--   ST_OBS_BLOCKED  : "ObSt S" (or "ObStPS" if Police Mode is also armed)
--   ST_POLICE_DRIVE : "POL  <cmd>" where <cmd> is F, b, L, r, or S
--   ST_NORMAL       : "     <cmd>" where <cmd> is F, b, L, r, or S
entity seven_seg_driver is
    port (
        state_in      : in  sys_state_t;
        safe_cmd      : in  cmd_t;
        police_active : in  std_logic;
        hex5          : out std_logic_vector(7 downto 0);
        hex4          : out std_logic_vector(7 downto 0);
        hex3          : out std_logic_vector(7 downto 0);
        hex2          : out std_logic_vector(7 downto 0);
        hex1          : out std_logic_vector(7 downto 0);
        hex0          : out std_logic_vector(7 downto 0)
    );
end entity seven_seg_driver;

architecture rtl of seven_seg_driver is
begin

    process(state_in, safe_cmd, police_active)
        variable d5, d4, d3, d2, d1, d0 : std_logic_vector(6 downto 0);
    begin
        d5 := SEG_BLANK;
        d4 := SEG_BLANK;
        d3 := SEG_BLANK;
        d2 := SEG_BLANK;
        d1 := SEG_BLANK;
        d0 := SEG_BLANK;

        case state_in is
            when ST_OFF =>
                -- "OFF   "
                d5 := SEG_O;
                d4 := SEG_F;
                d3 := SEG_F;

            when ST_OBS_BLOCKED =>
                -- "ObSt S" (if Police also active, show P on HEX1)
                d5 := SEG_O;
                d4 := SEG_B;
                d3 := SEG_S;
                d2 := SEG_T;
                if police_active = '1' then
                    d1 := SEG_P;
                else
                    d1 := SEG_BLANK;
                end if;
                d0 := SEG_S;

            when ST_POLICE_DRIVE =>
                -- "POL  <cmd>"
                d5 := SEG_P;
                d4 := SEG_O;
                d3 := SEG_L;
                d0 := cmd_to_seg(safe_cmd);

            when ST_NORMAL =>
                -- "     <cmd>"
                d0 := cmd_to_seg(safe_cmd);
        end case;

        -- Bit 7 is the decimal point (active-LOW, '1' = OFF)
        hex5 <= '1' & d5;
        hex4 <= '1' & d4;
        hex3 <= '1' & d3;
        hex2 <= '1' & d2;
        hex1 <= '1' & d1;
        hex0 <= '1' & d0;
    end process;

end architecture rtl;
