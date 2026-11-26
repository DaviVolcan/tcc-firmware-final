# CMSIS-DSP (subconjunto vendorizado à mão)

Diferente do resto de `Drivers/**`, este diretório **não é gerado pelo
STM32CubeMX** — o CMSIS-DSP não aparece no gerenciador de packs da versão de
CubeMX em uso neste projeto. Foi baixado manualmente do repositório oficial
[`ARM-software/CMSIS-DSP`](https://github.com/ARM-software/CMSIS-DSP), tag
`v1.17.1`, licença Apache-2.0 (preservada em cada arquivo).

Ver ROADMAP.md (Fase 10) e CLAUDE.md ("Vendoring manual da CMSIS-DSP") para o
contexto completo.

## Escopo (deliberadamente mínimo)

Só o necessário para `Foc_Clarke`/`Foc_Park`/`Foc_InvPark` (`Core/Src/foc.c`):

- `arm_clarke_f32`, `arm_park_f32`, `arm_inv_park_f32`, `arm_inv_clarke_f32` —
  funções `__STATIC_FORCEINLINE` dentro de `Include/dsp/controller_functions.h`,
  sem `.c` próprio (não há nada pra compilar além do header).
- `arm_sin_cos_f32` — único `.c` real vendorizado
  (`Source/ControllerFunctions/arm_sin_cos_f32.c`), usado pelo `Foc_Park`/
  `Foc_InvPark` pra converter θ (rad, convenção do projeto) em sen/cos (a
  função da lib espera **graus**, conversão feita em `foc.c`).
- `Source/CommonTables/arm_common_tables.c` — **arquivo original tem ~45k
  linhas** (tabelas de FFT/RFFT/compressão não usadas aqui). Este arquivo
  contém só a tabela `sinTable_f32` que `arm_sin_cos_f32` precisa, extraída
  verbatim do original (mesmos 513 valores, mesma licença) — ver comentário
  de cabeçalho no próprio arquivo.
- Headers restantes (`arm_math_types.h`, `arm_math_memory.h`,
  `arm_common_tables.h`, `dsp/none.h`, `dsp/utils.h`,
  `dsp/basic_math_functions.h`, `dsp/fast_math_functions.h`,
  `PrivateInclude/arm_compiler_specific.h`) são dependências transitivas de
  inclusão da CMSIS-DSP — trazidos como estão, sem edição.

Nenhum define de configuração é necessário (`ARM_DSP_CUSTOM_CONFIG` não é
usado) — a lib escolhe automaticamente o caminho certo via macros padrão do
compilador (`__ARM_FEATURE_DSP` no alvo Cortex-M4, ausente no host x86 dos
testes). Validado compilando com `arm-none-eabi-gcc` (alvo,
`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard`) e `gcc` puro (testes de
host, `tests/test_foc.c`) sem warnings em nenhum dos dois.

## Atualizar/expandir no futuro

Se uma fase futura precisar de mais funções da CMSIS-DSP, repetir o mesmo
processo (baixar do release oficial, trazer só o necessário) em vez de
importar a lib inteira.
