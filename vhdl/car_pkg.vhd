library ieee;
use ieee.std_logic_1164.all;

package car_pkg is

    -- User / Safe movement commands
    type cmd_t is (
        CMD_STOP,
        CMD_FORWARD,
        CMD_BACKWARD,
        CMD_LEFT,
        CMD_RIGHT
    );

    -- Top-level priority FSM operating states
    -- Priority order: ST_OFF > ST_OBS_BLOCKED > ST_POLICE_DRIVE > ST_NORMAL
    type sys_state_t is (
        ST_OFF,
        ST_OBS_BLOCKED,
        ST_POLICE_DRIVE,
        ST_NORMAL
    );

    -- Active-LOW 7-segment patterns: bit(6 downto 0) = (g, f, e, d, c, b, a)
    -- '0' = LED segment ON, '1' = LED segment OFF
    constant SEG_BLANK : std_logic_vector(6 downto 0) := "1111111";
    constant SEG_F     : std_logic_vector(6 downto 0) := "0001110"; -- F
    constant SEG_B     : std_logic_vector(6 downto 0) := "0000011"; -- b
    constant SEG_L     : std_logic_vector(6 downto 0) := "1000111"; -- L
    constant SEG_R     : std_logic_vector(6 downto 0) := "0101111"; -- r
    constant SEG_S     : std_logic_vector(6 downto 0) := "0010010"; -- S
    constant SEG_O     : std_logic_vector(6 downto 0) := "1000000"; -- O
    constant SEG_P     : std_logic_vector(6 downto 0) := "0001100"; -- P
    constant SEG_T     : std_logic_vector(6 downto 0) := "0000111"; -- t
    constant SEG_DASH  : std_logic_vector(6 downto 0) := "0111111"; -- -

    -- Helper function to map movement command to its 7-segment character
    function cmd_to_seg(c : cmd_t) return std_logic_vector;

end package car_pkg;

package body car_pkg is

    function cmd_to_seg(c : cmd_t) return std_logic_vector is
    begin
        case c is
            when CMD_FORWARD  => return SEG_F;
            when CMD_BACKWARD => return SEG_B;
            when CMD_LEFT     => return SEG_L;
            when CMD_RIGHT    => return SEG_R;
            when CMD_STOP     => return SEG_S;
        end case;
    end function cmd_to_seg;

end package body car_pkg;
