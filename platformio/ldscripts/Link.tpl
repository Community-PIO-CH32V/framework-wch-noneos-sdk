/*
 * Linker script template for every single-core series (all but CH32H41x).
 *
 * Filled in by the platform (builder/frameworks/noneos_sdk.py): the MEMORY
 * regions, from the board's "upload" section (flash, RAM, RAMX) with
 * reservations subtracted; the stack size; and the "@if <expr>" / "@else" /
 * "@endif" lines, decided per series from the
 * switches below. They reproduce WCH's own linker scripts for each family:
 *
 *   stack_sized          .stack of __stack_size at the end of RAM (else:
 *                        only _eusrstack at the end of RAM, CH57x/CH572)
 *   heap_end             _heap_end at the start of the stack
 *   freertos_symbol      "plain" or "provide": __freertos_irq_stack_top
 *   vector_section       vector table in its own flash section (CH32, CH56x)
 *   highcode_init        .highcode_init: vector table + code copied to RAM
 *   highcode_init_lma    only the _highcode_init_lma marker (CH572)
 *   highcode             .highcode: code copied to RAM by the startup code
 *   vector_in_highcode   vector table at the start of .highcode (CH57x/58x/59x)
 *   vector_in_highcode_1k  same, 1K-aligned, without .vector_handler (CH572)
 *   wch_user_vectors     KEEP(wch_user_vectors) in .highcode (CH58x)
 *   highcode_lp          .highcode_lp sections in .highcode
 *   text_handle_reset    KEEP(.handle_reset) first in .text (CH5xx)
 *   text_sdata2          .sdata2 and .glue_7 in .text, not in .data (CH5xx)
 *   text_glue            .glue_7 in .text (CH56x)
 *   rt_symtab            RT-Thread's symbol tables in .text
 *   dalign               .dalign sets _data_vma (CH32 style)
 *   dalign_highcode      .dalign keeps 0x800 bytes or .highcode at the start
 *                        of RAM; _data_vma is set in .data (CH57x/58x/59x)
 *   dmadata              .DMADATA in RAMX (CH56x)
 */
ENTRY( _start )

@if stack_sized
__stack_size = #stack_size;

PROVIDE( _stack_size = __stack_size );
@endif

MEMORY
{
#memory
}

SECTIONS
{
	.init :
	{
		_sinit = .;
		. = ALIGN(4);
		KEEP(*(SORT_NONE(.init)))
		. = ALIGN(4);
		_einit = .;
	} >FLASH AT>FLASH

@if vector_section
	.vector :
	{
		*(.vector);
		. = ALIGN(64);
	} >FLASH AT>FLASH
@endif

@if highcode_init or highcode_init_lma
	.highcode_initlalign :
	{
		. = ALIGN(4);
		PROVIDE(_highcode_init_lma = .);
	} >FLASH AT>FLASH
@endif

@if highcode_init
	.highcode_init :
	{
		PROVIDE(_highcode_init_vma_start = .);
		. = ALIGN(1024);
		*(.vector);
		KEEP(*(SORT_NONE(.vector_handler)))
		*(.highcode_init);
		*(.highcode_init.*);
		. = ALIGN(4);
		PROVIDE(_highcode_init_vma_end = .);
	} >RAM AT>FLASH
@endif

@if highcode
	.highcodelalign :
	{
		. = ALIGN(4);
		PROVIDE(_highcode_lma = .);
	} >FLASH AT>FLASH

	.highcode :
	{
		. = ALIGN(4);
		PROVIDE(_highcode_vma_start = .);
@if vector_in_highcode
		*(.vector);
		KEEP(*(SORT_NONE(.vector_handler)))
@endif
@if vector_in_highcode_1k
		. = ALIGN(1024);
		*(.vector);
@endif
@if wch_user_vectors
		. = ALIGN(4);
		KEEP(*(wch_user_vectors))
		. = ALIGN(4);
@endif
		*(.highcode);
		*(.highcode.*);
@if highcode_lp
		*(.highcode_lp);
		*(.highcode_lp.*);
@endif
		. = ALIGN(4);
		PROVIDE(_highcode_vma_end = .);
	} >RAM AT>FLASH
@endif

	.text :
	{
		. = ALIGN(4);
@if text_handle_reset
		KEEP(*(SORT_NONE(.handle_reset)))
@endif
		*(.text)
		*(.text.*)
		*(.rodata)
		*(.rodata*)
@if text_sdata2
		*(.sdata2.*)
@endif
@if text_sdata2 or text_glue
		*(.glue_7)
		*(.glue_7t)
@endif
		*(.gnu.linkonce.t.*)
@if rt_symtab
		/* RT-Thread's tables; empty and free for other frameworks. */
		. = ALIGN(4);
		__fsymtab_start = .;
		KEEP(*(FSymTab))
		__fsymtab_end = .;
		. = ALIGN(4);
		__vsymtab_start = .;
		KEEP(*(VSymTab))
		__vsymtab_end = .;
		. = ALIGN(4);
		__rt_init_start = .;
		KEEP(*(SORT(.rti_fn*)))
		__rt_init_end = .;
		. = ALIGN(4);
		__rtmsymtab_start = .;
		KEEP(*(RTMSymTab))
		__rtmsymtab_end = .;
@endif
		. = ALIGN(4);
	} >FLASH AT>FLASH

	.fini :
	{
		KEEP(*(SORT_NONE(.fini)))
		. = ALIGN(4);
	} >FLASH AT>FLASH

	PROVIDE( _etext = . );
	PROVIDE( _eitcm = . );

	.preinit_array :
	{
		PROVIDE_HIDDEN (__preinit_array_start = .);
		KEEP (*(.preinit_array))
		PROVIDE_HIDDEN (__preinit_array_end = .);
	} >FLASH AT>FLASH

	.init_array :
	{
		PROVIDE_HIDDEN (__init_array_start = .);
		KEEP (*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
		KEEP (*(.init_array EXCLUDE_FILE (*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o ) .ctors))
		PROVIDE_HIDDEN (__init_array_end = .);
	} >FLASH AT>FLASH

	.fini_array :
	{
		PROVIDE_HIDDEN (__fini_array_start = .);
		KEEP (*(SORT_BY_INIT_PRIORITY(.fini_array.*) SORT_BY_INIT_PRIORITY(.dtors.*)))
		KEEP (*(.fini_array EXCLUDE_FILE (*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o ) .dtors))
		PROVIDE_HIDDEN (__fini_array_end = .);
	} >FLASH AT>FLASH

	.ctors :
	{
		/* crtbegin.o's .ctors first and crtend.o's last, see GCC's crtstuff. */
		KEEP (*crtbegin.o(.ctors))
		KEEP (*crtbegin?.o(.ctors))
		KEEP (*(EXCLUDE_FILE (*crtend.o *crtend?.o ) .ctors))
		KEEP (*(SORT(.ctors.*)))
		KEEP (*(.ctors))
	} >FLASH AT>FLASH

	.dtors :
	{
		KEEP (*crtbegin.o(.dtors))
		KEEP (*crtbegin?.o(.dtors))
		KEEP (*(EXCLUDE_FILE (*crtend.o *crtend?.o ) .dtors))
		KEEP (*(SORT(.dtors.*)))
		KEEP (*(.dtors))
	} >FLASH AT>FLASH

@if dalign
	.dalign :
	{
		. = ALIGN(4);
		PROVIDE(_data_vma = .);
	} >RAM AT>FLASH
@endif
@if dalign_highcode
	.dalign :
	{
		. = ORIGIN(RAM) + MAX(0x800, SIZEOF(.highcode));
	} >RAM AT>FLASH
@endif

	.dlalign :
	{
		. = ALIGN(4);
		PROVIDE(_data_lma = .);
	} >FLASH AT>FLASH

	.data :
	{
@if not dalign
		. = ALIGN(4);
		PROVIDE(_data_vma = .);
@endif
		*(.gnu.linkonce.r.*)
		*(.data .data.*)
		*(.gnu.linkonce.d.*)
		. = ALIGN(8);
		PROVIDE( __global_pointer$ = . + 0x800 );
		*(.sdata .sdata.*)
@if not text_sdata2
		*(.sdata2.*)
@endif
		*(.gnu.linkonce.s.*)
		. = ALIGN(8);
		*(.srodata.cst16)
		*(.srodata.cst8)
		*(.srodata.cst4)
		*(.srodata.cst2)
		*(.srodata .srodata.*)
		. = ALIGN(4);
		PROVIDE( _edata = .);
	} >RAM AT>FLASH

	.bss :
	{
		. = ALIGN(4);
		PROVIDE( _sbss = .);
		*(.sbss*)
		*(.gnu.linkonce.sb.*)
		*(.bss*)
		*(.gnu.linkonce.b.*)
		*(COMMON*)
		. = ALIGN(4);
		PROVIDE( _ebss = .);
	} >RAM AT>FLASH

	PROVIDE( _end = _ebss);
	PROVIDE( end = . );

@if dmadata
	.DMADATA :
	{
		. = ALIGN(16);
		PROVIDE( _dmadata_start = .);
		*(.dmadata*)
		*(.dmadata.*)
		. = ALIGN(16);
		PROVIDE( _dmadata_end = .);
	} >RAMX AT>FLASH
@endif

@if stack_sized
	.stack ORIGIN(RAM) + LENGTH(RAM) - __stack_size :
	{
@if heap_end
		PROVIDE( _heap_end = . );
@endif
		. = ALIGN(4);
		PROVIDE(_susrstack = . );
		. = . + __stack_size;
		PROVIDE( _eusrstack = .);
@if freertos_symbol == "plain"
		/* unused unless FreeRTOS is built */
		__freertos_irq_stack_top = .;
@endif
@if freertos_symbol == "provide"
		PROVIDE( __freertos_irq_stack_top = .);
@endif
	} >RAM
@else
	.stack ORIGIN(RAM) + LENGTH(RAM) :
	{
		. = ALIGN(4);
		PROVIDE(_eusrstack = . );
	} >RAM
@endif
}
