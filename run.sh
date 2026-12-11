#!/bin/sh
set -eu
mkdir -p build
case "${1:-}" in
    replay)
        case_name=${2:-normal}
        case "$case_name" in normal|boundary) ;; *) echo "Unknown case" >&2; exit 2 ;; esac
        iverilog -g2005 -s trace_tb -P "trace_tb.FILE=\"samples/$case_name.hex\"" -o build/trace.vvp fixture/trace_rom.v fixture/trace_tb.v
        vvp build/trace.vvp
        test -s build/input.vcd
        ;;
    pins)
        case "${2:-normal}" in normal) boundary=0 ;; boundary) boundary=1 ;; *) exit 2 ;; esac
        iverilog -g2005 -s pin_tb -P pin_tb.BOUNDARY=$boundary -o build/pin.vvp fixture/pin_tb.v
        vvp build/pin.vvp
        test -s build/pins.vcd
        ;;
    environment)
        case "${2:-normal}" in normal) boundary=0 ;; boundary) boundary=1 ;; *) exit 2 ;; esac
        iverilog -g2005 -s environment_tb -P environment_tb.BOUNDARY=$boundary -o build/environment.vvp fixture/environment_tb.v
        vvp build/environment.vvp
        test -s build/environment.vcd
        ;;
    test)
        shift
        exec sh sim/run_tests.sh "$@"
        ;;
    synth-fixture)
        yosys -Q -p 'read_verilog fixture/trace_rom.v; hierarchy -check -top trace_rom; proc; select -assert-none t:$dlatch t:$adlatch; synth -top trace_rom; check -assert; write_json build/fixture.json' > build/fixture-synth.log
        test -s build/fixture.json
        tail -n 28 build/fixture-synth.log
        ;;
    synth)
        shift
        top=${1:?top module required}
        shift
        test "$#" -ge 1
        yosys -Q -p "read_verilog $*; hierarchy -check -top $top; proc; select -assert-none t:\$dlatch t:\$adlatch; synth -top $top; check -assert; write_json build/netlist.json" > build/synth.log
        test -s build/netlist.json
        ;;
    *) echo 'Usage: sh run.sh replay normal|boundary; sh run.sh synth-fixture; sh run.sh synth TOP RTL...' >&2; exit 2 ;;
esac
