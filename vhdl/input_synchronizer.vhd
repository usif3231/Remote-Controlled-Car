library ieee;
use ieee.std_logic_1164.all;

-- Two-stage flip-flop synchronizer for asynchronous external inputs
-- (IR sensors, switches, ESP32-CAM GPIO lines) to prevent metastability.
entity input_synchronizer is
    generic (
        WIDTH     : positive  := 1;
        INIT_VAL  : std_logic := '0'
    );
    port (
        clk       : in  std_logic;
        rst_n     : in  std_logic;
        async_in  : in  std_logic_vector(WIDTH - 1 downto 0);
        sync_out  : out std_logic_vector(WIDTH - 1 downto 0)
    );
end entity input_synchronizer;

architecture rtl of input_synchronizer is
    signal stage1 : std_logic_vector(WIDTH - 1 downto 0) := (others => INIT_VAL);
    signal stage2 : std_logic_vector(WIDTH - 1 downto 0) := (others => INIT_VAL);
begin

    process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                stage1 <= (others => INIT_VAL);
                stage2 <= (others => INIT_VAL);
            else
                stage1 <= async_in;
                stage2 <= stage1;
            end if;
        end if;
    end process;

    sync_out <= stage2;

end architecture rtl;
