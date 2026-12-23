# Host-side tools the cFE build needs to produce table images:
#   elf2cfetbl  converts each compiled table object into a .tbl file
#   tblCRCTool  computes the CRC that cFE TBL checks on load
project(CFETOOLS C)

add_subdirectory(tblCRCTool)
add_subdirectory(elf2cfetbl)
