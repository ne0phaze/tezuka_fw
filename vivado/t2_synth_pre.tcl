# Guard against Vivado HARTGDspAbsorbTernaryAdder crash when synthesizing combined DVB-T + DVB-T2 RX
catch { set_param synth.elaboration.rodinMoreOptions "rt::set_parameter mergeTernaryAdderInSingleDsp false" }
