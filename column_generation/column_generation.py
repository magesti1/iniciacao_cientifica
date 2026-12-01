"""Geração de colunas com balanço no mestre e sincronização durante o voo."""
from geracao_colunas import COM_BALANCO, gerar_colunas, resolver_mestre_binario


def columnGeneration(dadosProblema, config=COM_BALANCO):
    if not config.balancear:
        raise ValueError('Use column_generation_no_sync para o mestre sem balanço.')
    return gerar_colunas(dadosProblema, config)


def solveBinaryMasterProblem(dadosProblema, resultado, folderName='solutionsMestre'):
    from resultados import exportar_cg
    inteiro = resolver_mestre_binario(dadosProblema, resultado)
    if folderName is not None:
        exportar_cg(dadosProblema, inteiro, folderName, metodo='cg_com_balanco')
    return inteiro
