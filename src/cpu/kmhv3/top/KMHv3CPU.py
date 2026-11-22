from m5.params import *
from m5.objects.ClockedObject import ClockedObject

class KMHv3CPU(ClockedObject):
    type = 'KMHv3CPU'
    cxx_header = 'cpu/kmhv3/top/kmhv3_cpu.hh'
    cxx_class = 'gem5::kmhv3::KMHv3CPU'

    generic_rv_cpt = Param.String('', 'Path to baremetal binary or .zstd checkpoint')
    raw_cpt = Param.Bool(False, 'Whether generic_rv_cpt is raw binary rather than .zstd')
    gcpt_restorer = Param.String('', 'Path to GCPT restorer binary')
    difftest_ref_so = Param.String('', 'Path to NEMU reference shared object')
    trace_file = Param.String('', 'Path to JSONL commit trace output')
    max_cycles = Param.UInt64(500000, 'Maximum simulation cycles')
    max_insts = Param.UInt64(0, 'Maximum retired instructions (0 = unlimited)')
    ram_size = Param.MemorySize('8GB', 'RAM size')
