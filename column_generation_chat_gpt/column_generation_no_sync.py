"""Versão original sem balanço no mestre; ainda sincroniza o voo por padrão."""
from geracao_colunas import SEM_BALANCO, gerar_colunas, resolver_mestre_binario


def columnGeneration(dadosProblema, config=SEM_BALANCO):
    if config.balancear:
        raise ValueError('Use column_generation para o mestre com balanço.')
    return gerar_colunas(dadosProblema, config)


def solveBinaryMasterProblem(dadosProblema, resultado, folderName='solutionsMestre'):
    from resultados import exportar_cg
    inteiro = resolver_mestre_binario(dadosProblema, resultado)
    if folderName is not None:
        exportar_cg(dadosProblema, inteiro, folderName, metodo='cg_sem_balanco')
    return inteiro
