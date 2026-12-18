//==============================================================================
// Copyright K.K.
//
// Module      : pka_defs
// Description : Centralized RTL macro definitions: system/register encodings,
//               accelerator configuration constants, and bus response codes.
//
//==============================================================================

`ifndef PKA_DEFINES_FILE
`define PKA_DEFINES_FILE

// ---------------------------------------------------------------------------
// System, register, opcode and field encodings
// ---------------------------------------------------------------------------


`define PKA_REG_ADDR_WIDTH                   7
`define PKA_SYS_ADDR_WIDTH                   15      // Setup for type-2 memory map
`define PKA_SYS_DATA_WIDTH_LOG2              5       // 32-bit I/O (ALWAYS!)
  `define PKA_SYS_DATA_WIDTH                 (1 << `PKA_SYS_DATA_WIDTH_LOG2)
`define PKA_CNTL_REG_OFFSET                 `PKA_REG_ADDR_WIDTH'h00
`define PKA_NEXT_FETCH_REG_OFFSET           `PKA_REG_ADDR_WIDTH'h04    // Fetch index
`define PKA_RET_CODE_REG_OFFSET             `PKA_REG_ADDR_WIDTH'h08    // Return error code
`define PKA_BUILD_CFG_REG_OFFSET            `PKA_REG_ADDR_WIDTH'h0C
`define PKA_STACK_REG_OFFSET                `PKA_REG_ADDR_WIDTH'h10
`define PKA_INSTRUCTIONS_SINCE_GO_REG_OFFSET `PKA_REG_ADDR_WIDTH'h14
`define PKA_CONFIG_REG_OFFSET               `PKA_REG_ADDR_WIDTH'h1C    // Interrupt enable, endian, etc.
`define PKA_STAT_REG_OFFSET                 `PKA_REG_ADDR_WIDTH'h20
`define PKA_FLAGS_REG_OFFSET                `PKA_REG_ADDR_WIDTH'h24
`define PKA_CYCLES_UNTIL_HALT_REG_OFFSET    `PKA_REG_ADDR_WIDTH'h28    // Watch dog
`define PKA_CYCLES_SINCE_GO_REG_OFFSET      `PKA_REG_ADDR_WIDTH'h2C
`define PKA_IDX_I_REG_OFFSET                `PKA_REG_ADDR_WIDTH'h30
`define PKA_IDX_J_REG_OFFSET                `PKA_REG_ADDR_WIDTH'h34
`define PKA_IDX_K_REG_OFFSET                `PKA_REG_ADDR_WIDTH'h38
`define PKA_IDX_L_REG_OFFSET                `PKA_REG_ADDR_WIDTH'h3C
`define PKA_IE_REG_OFFSET                   `PKA_REG_ADDR_WIDTH'h40
`define PKA_PROBABILITY_VALUE_OFFSET        `PKA_REG_ADDR_WIDTH'h44
`define PKA_PROBABILITY_SEED_OFFSET         `PKA_REG_ADDR_WIDTH'h48
`define PKA_BANK_SWITCH_A_OFFSET            `PKA_REG_ADDR_WIDTH'h50
`define PKA_BANK_SWITCH_B_OFFSET            `PKA_REG_ADDR_WIDTH'h54
`define PKA_BANK_SWITCH_C_OFFSET            `PKA_REG_ADDR_WIDTH'h58
`define PKA_BANK_SWITCH_D_OFFSET            `PKA_REG_ADDR_WIDTH'h5C
`define PKA_PAST_LAST_REG_OFFSET            (`PKA_BANK_SWITCH_D_OFFSET+4)
`define PKA_MEM_BASE_INCREMENT              `PKA_SYS_ADDR_WIDTH'h400
`define PKA_REG_BASE                        `PKA_SYS_ADDR_WIDTH'h0
`define PKA_REG_TOP                          (`PKA_REG_BASE+`PKA_PAST_LAST_REG_OFFSET)
`define PKA_MEM_A_BASE                       `PKA_MEM_BASE_INCREMENT
`define PKA_MEM_A_TOP                        (`PKA_MEM_A_BASE+`PKA_MEM_BASE_INCREMENT)
`define PKA_MEM_B_BASE                       `PKA_MEM_A_TOP
`define PKA_MEM_B_TOP                        (`PKA_MEM_B_BASE+`PKA_MEM_BASE_INCREMENT)
`define PKA_MEM_C_BASE                       `PKA_MEM_B_TOP
`define PKA_MEM_C_TOP                        (`PKA_MEM_C_BASE+`PKA_MEM_BASE_INCREMENT)
`define PKA_MEM_D_BASE                       `PKA_MEM_C_TOP
`define PKA_MEM_D_TOP                        (`PKA_MEM_D_BASE+(2*`PKA_MEM_BASE_INCREMENT))
`define PKA_FW_ADDR_WORD_WIDTH_LOG2_MAX      12
`define PKA_SEQ_PC_REG_WIDTH                 (`PKA_FW_ADDR_WORD_WIDTH_LOG2_MAX + 2)
`define PKA_CODE_MEM_SIZE                    (1 << `PKA_SEQ_PC_REG_WIDTH)
`define PKA_FW_DATA_WIDTH_LOG2               `PKA_SYS_DATA_WIDTH_LOG2
`define PKA_FW_DATA_WIDTH                    (1 << `PKA_FW_DATA_WIDTH_LOG2)
`define PKA_FW_HOST_BASE_TYPE_2             `PKA_SYS_ADDR_WIDTH'h4000
`define PKA_CODE_MEM_BASE                    `PKA_FW_HOST_BASE_TYPE_2
`define PKA_CODE_MEM_TOP                     (`PKA_CODE_MEM_BASE+`PKA_CODE_MEM_SIZE)
`define PKA_MEM_BANK_A                       0
`define PKA_MEM_BANK_B                       1
`define PKA_MEM_BANK_C                       2
`define PKA_MEM_BANK_D                       3
`define PKA_SIZE_FIELD_REG_WIDTH             5
`define PKA_SIZE_REG_WIDTH                   3
`define PKA_SIZE_PARTIAL_REG_WIDTH           8
`define PKA_FLAGS_REG_WIDTH                  2
`define PKA_WATCHDOG_WIDTH                   32
`define PKA_CYCLE_CNTR_WIDTH                 32
`define PKA_INSTRUCT_CNTR_WIDTH              32
`define PKA_FAULT_MODE_WIDTH                 8
`define PKA_PROBABILITY_WIDTH                31
`define PKA_USER_FLAGS_WIDTH                 4
`define PKA_FLAGS_BUS_WIDTH                  (4+`PKA_USER_FLAGS_WIDTH)
`define PKA_SPTR_REG_WIDTH                   4
`define PKA_SPTR_REG_BASE                    0
`define PKA_FSTACK_VALUE_WIDTH               `PKA_FW_ADDR_WORD_WIDTH_LOG2_MAX
`define PKA_FSTACK_VALUE_BASE                16
`define PKA_MAX_SPTR_WIDTH                   `PKA_SPTR_REG_WIDTH
`define PKA_MAX_SPTR_BASE                    8
`define PKA_SEQ_OPCODE_FIELD_WIDTH           5
`define PKA_SEQ_OPCODE_FIELD_BASE            27
`define PKA_SEQ_OPTION_FIELD_WIDTH           3
`define PKA_SEQ_OPTION_FIELD_BASE            24
`define PKA_SEQ_INDEX_FIELD_WIDTH            3
`define PKA_SEQ_INDEX_FIELD_BASE             21
`define PKA_SEQ_INDEX_SRC1_FIELD_BASE        18
`define PKA_SEQ_INDEX_SRC2_FIELD_BASE        15
`define PKA_SEQ_BANK_FIELD_WIDTH             2
`define PKA_SEQ_REG_FIELD_WIDTH              3
`define PKA_SEQ_BANK_FIELD_X_BASE            19
`define PKA_SEQ_REG_FIELD_X_BASE             16
`define PKA_SEQ_BANK_FIELD_Y_BASE            14
`define PKA_SEQ_REG_FIELD_Y_BASE             11
`define PKA_SEQ_BANK_FIELD_R_BASE            9
`define PKA_SEQ_REG_FIELD_R_BASE             6
`define PKA_SEQ_INDEX_REG_WIDTH              16
`define PKA_SEQ_HALT_CODE_FIELD_WIDTH        8
`define PKA_SEQ_HALT_CODE_FIELD_BASE         0
`define PKA_BANK_SWITCH_WIDTH                2
`define PKA_ALU_SIZE_ENUM_WIDTH              2
`define PKA_INDEX_ENCODING_S                 3'b000
`define PKA_INDEX_ENCODING_I                 3'b100
`define PKA_INDEX_ENCODING_J                 3'b101
`define PKA_INDEX_ENCODING_K                 3'b110
`define PKA_INDEX_ENCODING_L                 3'b111
`define PKA_FLAG_ENCODING_Z                  3'b000
`define PKA_FLAG_ENCODING_C                  3'b001
`define PKA_FLAG_ENCODING_B                  3'b010
`define PKA_FLAG_ENCODING_M                  3'b011
`define PKA_FLAG_ENCODING_F0                 3'b100
`define PKA_FLAG_ENCODING_F1                 3'b101
`define PKA_FLAG_ENCODING_F2                 3'b110
`define PKA_FLAG_ENCODING_F3                 3'b111
`define PKA_ME_ALU_OP_SIZE_UNDEFINED             3'h0
`define PKA_ME_ALU_OP_SIZE_128                   3'h1
`define PKA_ME_ALU_OP_SIZE_256                   3'h2
`define PKA_ME_ALU_OP_SIZE_512                   3'h3
`define PKA_ME_ALU_OP_SIZE_1024                  3'h4
`define PKA_ME_ALU_OP_SIZE_2048                  3'h5
`define PKA_ME_ALU_OP_SIZE_4096                  3'h6
`define PKA_ME_ALU_OP_SIZE_8192                  3'h7
`define PKA_HALT                             5'b00000 // end of program: HALT!
`define PKA_LDI                              5'b00001 // load index register with value immediate
  `define PKA_LDI_IMMEDIATE                  3'h0  // load immediate in index
  `define PKA_LDI_PARTIAL                    3'h1  // load (partial << 5) into index
  `define PKA_LDI_RADIX                      3'h2  // Load radix in index
  `define PKA_LDI_LOG2_P                     3'h3  // load partial in index
  `define PKA_LDI_E_MAXR                     3'h4  // Load enumerated maximum radix
  `define PKA_LDI_DW                         3'h5  // Load the ALU datapath width into index
`define PKA_INDEX                            5'b00010 // index register operations
  `define PKA_INDEX_INC                      3'h0
  `define PKA_INDEX_DEC                      3'h1
  `define PKA_INDEX_MAX                      3'h2
  `define PKA_INDEX_ADD                      3'h4
  `define PKA_INDEX_SUB                      3'h5
  `define PKA_INDEX_MOV                      3'h6
`define PKA_BANK_SW                          5'b00011
  `define PKA_BANK_SW_INC                    3'h0
  `define PKA_BANK_SW_DEC                    3'h1
  `define PKA_BANK_SW_SET                    3'h2
`define PKA_JMPI                             5'b00100 // jump to address with options based on index value
  `define PKA_JMPI_UNCONDITIONAL             3'h0
  `define PKA_JMPI_INDEX_IS_0                3'h1
  `define PKA_JMPI_CALL                      3'h2
  `define PKA_JMPI_INDEX_IS_NON_0            3'h3
  `define PKA_JMPI_RETURN                    3'h4
  `define PKA_JMPI_DJNZ                      3'h5 // decrement index register and jump to address if result of the decrement is not zero
  `define PKA_JMPI_PROBABLY                  3'h6 // Jump if probability LFSR says so.
    `define PKA_JMPI_PROBABLY_P_GE_L         3'h0 // Jump if probability register is >= LFSR.
    `define PKA_JMPI_PROBABLY_P_LT_L         3'h1 // Jump if probability register is < LFSR.
`define PKA_JNZDEC                           5'b00101 // if the index is not zero, decrement index register and jump to address (subtly different!)
`define PKA_JMPF                             5'b00110 // conditional jump for membit set/clear or carry bit set/clear
  `define PKA_JMPF_FLAG_IS_0                 3'b001
  `define PKA_JMPF_FLAG_IS_1                 3'b011
`define PKA_FLAGS_SET_CLR                    5'b01001
  `define PKA_FLAGS_CLR                      3'b000
  `define PKA_FLAGS_SET                      3'b001
`define PKA_ME_ALU_MULT                      5'b11001
`define PKA_ME_ALU_ADD                       5'b11010
`define PKA_ME_ALU_SUB                       5'b11011
`define PKA_ME_ALU_BOOLEAN                   5'b11100
  `define PKA_ME_ALU_OP_ADD_SP               3'h0
  `define PKA_ME_ALU_OP_ADDC_SP              3'h4
  `define PKA_ME_ALU_OP_MULT_SP              3'h0
  `define PKA_ME_ALU_OP_MULT_LO              3'h1
  `define PKA_ME_ALU_OP_MULT_SQR             3'h2
  `define PKA_ME_ALU_OP_MULT_SPC             3'h4
  `define PKA_ME_ALU_OP_MULT_SQRC            3'h5
  `define PKA_ME_ALU_OP_SUB_SP               3'h0
  `define PKA_ME_ALU_OP_SUB_SP_CMP           3'h1
  `define PKA_ME_ALU_OP_SUB_SP_BRW           3'h2
  `define PKA_ME_ALU_OP_SUB_SP_CMP_BRW       3'h3
  `define PKA_ME_ALU_OP_BOOL_AND             3'h0
  `define PKA_ME_ALU_OP_BOOL_NAND            3'h1
  `define PKA_ME_ALU_OP_BOOL_OR              3'h2
  `define PKA_ME_ALU_OP_BOOL_NOR             3'h3
  `define PKA_ME_ALU_OP_BOOL_XOR             3'h4
  `define PKA_ME_ALU_OP_BOOL_XNOR            3'h5
`define PKA_MOV                              5'b01000
  `define PKA_MOV_MOV                        3'b0
  `define PKA_MOV_SHIFT_RIGHT                3'h1
  `define PKA_MOV_SHIFT_LEFT                 3'h2
  `define PKA_MOV_ZERO                       3'h3
  `define PKA_MOV_ONE                        3'h4
  `define PKA_MOV_MSB                        3'h5
  `define PKA_MOV_NORM_521                   3'h6
  `define PKA_MOV_FULL                       3'h7
`define PKA_FF1                              5'b01010
  `define PKA_FF1_FULL                       3'b000
  `define PKA_FF1_PARTIAL                    3'b001
`define PKA_MEMBIT                           5'b01101
  `define PKA_MEMBIT_TEST                    3'h0
  `define PKA_MEMBIT_CLR                     3'h1
  `define PKA_MEMBIT_SET                     3'h2
    `define PKA_MEMBIT_XXX_LSB                 3'h0
    `define PKA_MEMBIT_XXX_MSB                 3'h1
  `define PKA_MEMBIT_TEST_DIR                3'h3
  `define PKA_MEMBIT_CLR_DIR                 3'h4
  `define PKA_MEMBIT_SET_DIR                 3'h5
`define PKA_NOP                              5'b11111
`define PKA_PQC                              5'b10110
`define PKA_FAULT_MODE_NONE                      0
`define PKA_FAULT_MODE_BAD_OPCODE                1
`define PKA_FAULT_MODE_FUNCTION_STACK_UNDERFLOW  2
`define PKA_FAULT_MODE_FUNCTION_STACK_OVERFLOW   3
`define PKA_FAULT_MODE_WATCHDOG                  4
`define PKA_FAULT_MODE_HOST_TERMINATE            5
`define PKA_FAULT_MODE_MEMORY_PORT_COLLISION     8
`define PKA_FAULT_MODE_INVALID_SIZE              9
`define PKA_REG_CNTL_GO_BIT                31
`define PKA_REG_CNTL_STOP_RQST_BIT         27
`define PKA_REG_CFG_ENDIAN_BYTE_SWAP_BIT   26
`define PKA_REG_CFG_DPA_ALT_ACCESS_BIT     0
`define PKA_REG_FIELD_WIDTH                `PKA_SIZE_FIELD_REG_WIDTH
`define PKA_REG_FIELD_LSB                  16
`define PKA_REG_FIELD_MSB                  ((`PKA_REG_FIELD_LSB+`PKA_REG_FIELD_WIDTH)-1)
`define PKA_REG_FIELD_BITS                 `PKA_REG_FIELD_MSB:`PKA_REG_FIELD_LSB
`define PKA_REG_SIZE_WIDTH                 `PKA_SIZE_FIELD_REG_WIDTH
`define PKA_REG_SIZE_LSB                   8
`define PKA_REG_SIZE_MSB                   ((`PKA_REG_SIZE_LSB+`PKA_REG_SIZE_WIDTH)-1)
`define PKA_REG_SIZE_BITS                  `PKA_REG_SIZE_MSB:`PKA_REG_SIZE_LSB
`define PKA_OP_SIZE_WIDTH                  `PKA_REG_SIZE_WIDTH  // NOTE: REG_SIZE != SIZE_REG!!
`define PKA_OP_SIZE_LSB                    `PKA_REG_SIZE_LSB
`define PKA_OP_SIZE_MSB                    ((`PKA_OP_SIZE_LSB+`PKA_OP_SIZE_WIDTH)-1)
`define PKA_OP_SIZE_BITS                   `PKA_OP_SIZE_MSB:`PKA_OP_SIZE_LSB
`define PKA_REG_SIZE_PARTIAL_WIDTH         `PKA_SIZE_PARTIAL_REG_WIDTH
`define PKA_REG_SIZE_PARTIAL_LSB           0
`define PKA_REG_SIZE_PARTIAL_MSB           ((`PKA_REG_SIZE_PARTIAL_LSB+`PKA_REG_SIZE_PARTIAL_WIDTH)-1)
`define PKA_REG_SIZE_PARTIAL_BITS          `PKA_REG_SIZE_PARTIAL_MSB:`PKA_REG_SIZE_PARTIAL_LSB
`define PKA_REG_STAT_IRQ_BIT               30
`define PKA_REG_RET_CODE_BUSY_BIT          31
`define PKA_REG_RET_CODE_IRQ_BIT           `PKA_REG_STAT_IRQ_BIT  // R/O copy
`define PKA_REG_RET_CODE_ZERO_BIT          28
`define PKA_REG_RET_CODE_DPA_BIT           27
`define PKA_REG_RET_CODE_DPA_WAITING_BIT   26
`define PKA_REG_RET_CODE_STACK_FAULT_WIDTH `PKA_FAULT_MODE_WIDTH
`define PKA_REG_RET_CODE_STACK_FAULT_LSB   16
`define PKA_REG_RET_CODE_STACK_FAULT_MSB   ((`PKA_REG_RET_CODE_STACK_FAULT_LSB+`PKA_REG_RET_CODE_STACK_FAULT_WIDTH)-1)
`define PKA_REG_RET_CODE_STACK_FAULT_BITS  `PKA_REG_RET_CODE_STACK_FAULT_MSB:`PKA_REG_RET_CODE_STACK_FAULT_LSB
`define PKA_REG_IE_IRQ_EN_BIT              `PKA_REG_STAT_IRQ_BIT
`define PKA_PROBABILITY_POLY_31            31'h50000000      // ((1 < 31) | (1 < 28))
`define PKA_PROBABILITY_POLY               `PKA_PROBABILITY_POLY_31
`define PKA_PROBABILITY_COMPARATOR_WIDTH   13
`define PKA_PROBABILITY_COMPARATOR_OFFSET  3
`define PKA_ALU_OP_SIZE_WIDTH            3
  `define PKA_ALU_OP_SIZE_128             1
  `define PKA_ALU_OP_SIZE_256             2
  `define PKA_ALU_OP_SIZE_512             3
  `define PKA_ALU_OP_SIZE_1024            4
  `define PKA_ALU_OP_SIZE_2048            5
  `define PKA_ALU_OP_SIZE_4096            6
  `define PKA_ALU_OP_SIZE_8192            7
`define PKA_ALU_OPERATION_WIDTH          3
  `define PKA_ALU_MULT                     1  // variations on X*Y
  `define PKA_ALU_ADD                      2  // variations on X+Y
  `define PKA_ALU_SUB                      3  // variations on X-Y
  `define PKA_ALU_BOOLEAN                  4  // variations on logical ops
`define PKA_ALU_OP_MODIFIER_WIDTH        3
  `define PKA_ALU_OP_ADD_SP                `PKA_ME_ALU_OP_ADD_SP
  `define PKA_ALU_OP_ADDC_SP               `PKA_ME_ALU_OP_ADDC_SP
  `define PKA_ALU_OP_MULT_SP               `PKA_ME_ALU_OP_MULT_SP
  `define PKA_ALU_OP_MULT_SPC              `PKA_ME_ALU_OP_MULT_SPC
  `define PKA_ALU_OP_MULT_LO               `PKA_ME_ALU_OP_MULT_LO
  `define PKA_ALU_OP_MULT_SQR              `PKA_ME_ALU_OP_MULT_SQR
  `define PKA_ALU_OP_MULT_SQRC             `PKA_ME_ALU_OP_MULT_SQRC
  `define PKA_ALU_OP_BOOL_AND              `PKA_ME_ALU_OP_BOOL_AND
  `define PKA_ALU_OP_BOOL_NAND             `PKA_ME_ALU_OP_BOOL_NAND
  `define PKA_ALU_OP_BOOL_OR               `PKA_ME_ALU_OP_BOOL_OR
  `define PKA_ALU_OP_BOOL_NOR              `PKA_ME_ALU_OP_BOOL_NOR
  `define PKA_ALU_OP_BOOL_XOR              `PKA_ME_ALU_OP_BOOL_XOR
  `define PKA_ALU_OP_BOOL_XNOR             `PKA_ME_ALU_OP_BOOL_XNOR
`define PKA_ALU_ALU_FLAGS_WIDTH          2
`define PKA_BUILD_FORMAT_WIDTH           2
  `define PKA_BUILD_FORMAT_TYPE_2          2
`define PKA_BUILD_FORMAT_TYPE            `PKA_BUILD_FORMAT_TYPE_2
`define PKA_FW_ADDR_WIDTH                ((`PKA_BUILD_FORMAT_TYPE == `PKA_BUILD_FORMAT_TYPE_2) ? 14 : 13)
`define PKA_BUILD_FW_RAM_WIDTH           3
  `define PKA_BUILD_FW_RAM_0               3'b000
  `define PKA_BUILD_FW_RAM_256             3'b001
  `define PKA_BUILD_FW_RAM_512             3'b010
  `define PKA_BUILD_FW_RAM_1024            3'b011
  `define PKA_BUILD_FW_RAM_2048            3'b100
  `define PKA_BUILD_FW_RAM_4096            3'b101
  `define PKA_BUILD_FW_RAM_DONT_CARE       3'b111 // A reserved value for now
`define PKA_BUILD_FW_ROM_WIDTH           3
  `define PKA_BUILD_FW_ROM_0               `PKA_BUILD_FW_RAM_0
  `define PKA_BUILD_FW_ROM_256             `PKA_BUILD_FW_RAM_256
  `define PKA_BUILD_FW_ROM_512             `PKA_BUILD_FW_RAM_512
  `define PKA_BUILD_FW_ROM_1024            `PKA_BUILD_FW_RAM_1024
  `define PKA_BUILD_FW_ROM_2048            `PKA_BUILD_FW_RAM_2048
  `define PKA_BUILD_FW_ROM_4096            `PKA_BUILD_FW_RAM_4096
  `define PKA_BUILD_FW_ROM_DONT_CARE       `PKA_BUILD_FW_RAM_DONT_CARE // A reserved value for now
`define PKA_BUILD_ECC_SIZE_WIDTH         2
  `define PKA_BUILD_ECC_SIZE_0             2'b00
  `define PKA_BUILD_ECC_SIZE_256           2'b01
  `define PKA_BUILD_ECC_SIZE_512           2'b10
  `define PKA_BUILD_ECC_SIZE_1024          2'b11
  `define PKA_BUILD_ECC_SIZE_UNDEFINED     `PKA_BUILD_ECC_SIZE_0 // Not sure what to do with this!
`define PKA_BUILD_RSA_SIZE_WIDTH         3
  `define PKA_BUILD_RSA_SIZE_0             3'b000
  `define PKA_BUILD_RSA_SIZE_512           3'b001
  `define PKA_BUILD_RSA_SIZE_1024          3'b010
  `define PKA_BUILD_RSA_SIZE_2048          3'b011
  `define PKA_BUILD_RSA_SIZE_4096          3'b100
  `define PKA_BUILD_RSA_SIZE_UNDEFINED     3'b111 // A reserved value for now
`define PKA_BUILD_ALU_SIZE_WIDTH         2
  `define PKA_BUILD_ALU_SIZE_32            2'b00
  `define PKA_BUILD_ALU_SIZE_64            2'b01
  `define PKA_BUILD_ALU_SIZE_128           2'b10
  `define PKA_BUILD_ALU_SIZE_256           2'b11
  `define PKA_BUILD_ALU_SIZE_UNDEFINED     `PKA_BUILD_ALU_SIZE_32 // Not sure what to do with this!
`define PKA_BUILD_TA_DPA_WIDTH           2
  `define PKA_BUILD_TA_DPA__NONE           2'b00
  `define PKA_BUILD_TA_DPA__TA_ONLY        2'b01
  `define PKA_BUILD_TA_DPA__TA_PLUS_DPA    2'b10
  `define PKA_BUILD_TA_DPA__RESERVED       2'b11
`define PKA_BUILD_BANK_SW_A_BASE         0
`define PKA_BUILD_BANK_SW_B_BASE         (`PKA_BUILD_BANK_SW_A_BASE+`PKA_BANK_SWITCH_WIDTH)
`define PKA_BUILD_BANK_SW_C_BASE         (`PKA_BUILD_BANK_SW_B_BASE+`PKA_BANK_SWITCH_WIDTH)
`define PKA_BUILD_BANK_SW_D_BASE         (`PKA_BUILD_BANK_SW_C_BASE+`PKA_BANK_SWITCH_WIDTH)
`define PKA_BUILD_FW_RAM_BASE            (`PKA_BUILD_BANK_SW_D_BASE+`PKA_BANK_SWITCH_WIDTH)
`define PKA_BUILD_FW_ROM_BASE            (`PKA_BUILD_FW_RAM_BASE+`PKA_BUILD_FW_RAM_WIDTH)
`define PKA_BUILD_ECC_SIZE_BASE          (`PKA_BUILD_FW_ROM_BASE+`PKA_BUILD_FW_ROM_WIDTH)
`define PKA_BUILD_RSA_SIZE_BASE          (`PKA_BUILD_ECC_SIZE_BASE+`PKA_BUILD_ECC_SIZE_WIDTH)
`define PKA_BUILD_ALU_SIZE_BASE          (`PKA_BUILD_RSA_SIZE_BASE+`PKA_BUILD_RSA_SIZE_WIDTH)
`define PKA_BUILD_TA_DPA_BASE            (`PKA_BUILD_ALU_SIZE_BASE+`PKA_BUILD_ALU_SIZE_WIDTH)
`define PKA_BUILD_FORMAT_BASE            30
`define PKA_BUILD_BANK_SW_A_BITS         ((`PKA_BUILD_BANK_SW_A_BASE+`PKA_BANK_SWITCH_WIDTH)-1):`PKA_BUILD_BANK_SW_A_BASE
`define PKA_BUILD_BANK_SW_B_BITS         ((`PKA_BUILD_BANK_SW_B_BASE+`PKA_BANK_SWITCH_WIDTH)-1):`PKA_BUILD_BANK_SW_B_BASE
`define PKA_BUILD_BANK_SW_C_BITS         ((`PKA_BUILD_BANK_SW_C_BASE+`PKA_BANK_SWITCH_WIDTH)-1):`PKA_BUILD_BANK_SW_C_BASE
`define PKA_BUILD_BANK_SW_D_BITS         ((`PKA_BUILD_BANK_SW_D_BASE+`PKA_BANK_SWITCH_WIDTH)-1):`PKA_BUILD_BANK_SW_D_BASE
`define PKA_BUILD_FW_RAM_BITS            ((`PKA_BUILD_FW_RAM_BASE+`PKA_BUILD_FW_RAM_WIDTH)-1):`PKA_BUILD_FW_RAM_BASE
`define PKA_BUILD_FW_ROM_BITS            ((`PKA_BUILD_FW_ROM_BASE+`PKA_BUILD_FW_ROM_WIDTH)-1):`PKA_BUILD_FW_ROM_BASE
`define PKA_BUILD_ECC_SIZE_BITS          ((`PKA_BUILD_ECC_SIZE_BASE+`PKA_BUILD_ECC_SIZE_WIDTH)-1):`PKA_BUILD_ECC_SIZE_BASE
`define PKA_BUILD_RSA_SIZE_BITS          ((`PKA_BUILD_RSA_SIZE_BASE+`PKA_BUILD_RSA_SIZE_WIDTH)-1):`PKA_BUILD_RSA_SIZE_BASE
`define PKA_BUILD_ALU_SIZE_BITS          ((`PKA_BUILD_ALU_SIZE_BASE+`PKA_ALU_SIZE_ENUM_WIDTH)-1):`PKA_BUILD_ALU_SIZE_BASE
`define PKA_BUILD_TA_DPA_BITS            ((`PKA_BUILD_TA_DPA_BASE+`PKA_BUILD_TA_DPA_WIDTH)-1):`PKA_BUILD_TA_DPA_BASE
`define PKA_BUILD_FORMAT_BITS            ((`PKA_BUILD_FORMAT_BASE+`PKA_BUILD_FORMAT_WIDTH)-1):`PKA_BUILD_FORMAT_BASE
`define PKA_BUILD_WIDTH                  32

// ---------------------------------------------------------------------------
// Accelerator configuration constants
// ---------------------------------------------------------------------------


`define PKA_RSA_OPERAND_BIT_WIDTH_LOG2   12
`define PKA_ECC_OPERAND_BIT_WIDTH_LOG2   10 // log2(max_ECC_size)
`define PKA_FW_MIX                      0
`define PKA_FW_RAM_SIZE_LOG2      12
`define PKA_FW_ROM_SIZE_LOG2      11
`define PKA_MEM_A_BANK_SW                1
`define PKA_MEM_B_BANK_SW                0
`define PKA_MEM_C_BANK_SW                0
`define PKA_MEM_D_BANK_SW                0
`define PKA_FW_SYMBOL_TABLE          "./casm/pka_fw_fw.sym"
`define PKA_ALU_DATA_WIDTH_LOG2          5
`define PKA_KARATSUBA_MIN_WIDTH          32
`define PKA_ALU_MULT_PIPE_STAGES        1
`define PKA_SIDE_CHANNEL_MODE               2
`define PKA_DTA_ENABLE               ((`PKA_SIDE_CHANNEL_MODE==1)||(`PKA_SIDE_CHANNEL_MODE==2))
`define PKA_DPA_ENABLE               (`PKA_SIDE_CHANNEL_MODE==2)
`define PKA_CFG_CONFIG_AXI_SL_ID_WIDTH      12
`define PKA_CFG_CONFIG_AXI_LEN_WIDTH          4
`define PKA_CFG_MIXED_FW_ROM_HOST_BASE          8192
`define PKA_FW_RAM_ADDR_WIDTH              (((`PKA_FW_MIX == 0)||(`PKA_FW_MIX == 2)) ? `PKA_FW_RAM_SIZE_LOG2 : 0)
`define PKA_FW_ROM_ADDR_WIDTH              (((`PKA_FW_MIX == 1)||(`PKA_FW_MIX == 2)) ? `PKA_FW_ROM_SIZE_LOG2 : 0)
`define PKA_FW_ROM_BASE                    (((`PKA_FW_ROM_ADDR_WIDTH > 0) && (`PKA_FW_RAM_ADDR_WIDTH > 0)) ? `PKA_CFG_MIXED_FW_ROM_HOST_BASE : 0)
`define PKA_ALU_MULTIPLIER_TYPE            ((`PKA_ALU_DATA_WIDTH_LOG2 == 5) ? 0 : 5)
`define PKA_ALU_MULTILPIER_TYPE            `PKA_ALU_MULTIPLIER_TYPE
`define PKA_MEM_DATA_WIDTH_LOG2            `PKA_ALU_DATA_WIDTH_LOG2
`define PKA_CFG_ECC_ONLY                        (`PKA_RSA_OPERAND_BIT_WIDTH_LOG2 == 0)
`define PKA_CFG_MEM_XYR_FUNDAMENTAL_ADDR_WIDTH  8
`define PKA_CFG_MEM_D_FUNDAMENTAL_ADDR_WIDTH    9
`define PKA_CFG_MEM_A_ADDR_WIDTH                (`PKA_CFG_MEM_XYR_FUNDAMENTAL_ADDR_WIDTH + `PKA_MEM_A_BANK_SW)
`define PKA_CFG_MEM_B_ADDR_WIDTH                (`PKA_CFG_MEM_XYR_FUNDAMENTAL_ADDR_WIDTH + `PKA_MEM_B_BANK_SW)
`define PKA_CFG_MEM_C_ADDR_WIDTH                (`PKA_CFG_MEM_XYR_FUNDAMENTAL_ADDR_WIDTH + `PKA_MEM_C_BANK_SW)
`define PKA_CFG_MEM_D_ADDR_WIDTH                (`PKA_CFG_MEM_D_FUNDAMENTAL_ADDR_WIDTH + `PKA_MEM_D_BANK_SW)
`define PKA_CFG_MEM_DATA_WIDTH                  (1 << `PKA_MEM_DATA_WIDTH_LOG2)
`define PKA_CFG_MEM_BE_WIDTH                    (`PKA_CFG_MEM_DATA_WIDTH >> `PKA_SYS_DATA_WIDTH_LOG2)
`define PKA_INCLUDE_SIDE_CHANNEL_LOGIC
`define PKA_INCLUDE_DPA_SIDE_CHANNEL_LOGIC
`define PKA_ALU_WIDTH_IS_32_BITS
`define PKA_INCLUDE_FW_RAM
`define PKA_INCLUDE_OP_SIZE_512
`define PKA_INCLUDE_OP_SIZE_1024
`define PKA_INCLUDE_ECC_OP_SIZE_1024
`define PKA_INCLUDE_OP_SIZE_2048
`define PKA_INCLUDE_OP_SIZE_4096


// ---------------------------------------------------------------------------
// Bus interface response definitions
// ---------------------------------------------------------------------------


`define PKA_AXI_RESP_WIDTH                          2
`define PKA_AXI_RESP_OKAY                           2'b00


`endif // PKA_DEFINES_FILE
