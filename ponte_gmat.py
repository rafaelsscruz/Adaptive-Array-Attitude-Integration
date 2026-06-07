import xmlrpc.client
import time
import os

# 1. Configuração de Conexão
try:
    gnuradio = xmlrpc.client.ServerProxy("http://127.0.0.1:8080")
except Exception as e:
    print(f"Erro ao conectar ao GNU Radio: {e}")
    exit()

# 2. Localização do arquivo (Caminho que você forneceu)
caminho = r"C:\Users\rafin\Downloads\gmat-win-R2022a\GMAT\output\ReportFile1.txt"

print("Iniciando extração automática do GMAT...")

def ler_e_enviar():
    # Abrimos o arquivo em modo leitura
    with open(caminho, 'r') as arquivo:
        # Movemos para o final para garantir que lemos as atualizações mais recentes
        # Se quiser ler desde o início, remova as duas linhas abaixo:
        arquivo.seek(0, os.SEEK_SET)
        
        while True:
            linha = arquivo.readline()
            
            # Se não houver linha nova, espera um pouco para o GMAT escrever
            if not linha:
                time.sleep(0.1)
                continue
            
            dados = linha.split()
            
            # Validação: Certifica que temos pelo menos 3 colunas numéricas
            if len(dados) >= 3:
                try:
                    # Ajuste os índices conforme a ordem no seu TXT
                    # Se Tempo está na coluna 0, os ângulos são 1, 2, 3
                    roll = float(dados[0]) 
                    pitch = float(dados[1])
                    yaw = float(dados[2])
                    
                    # Envio ao GNU Radio
                    gnuradio.set_roll(roll)
                    gnuradio.set_pitch(pitch)
                    gnuradio.set_yaw(yaw)
                    
                    # Log para acompanhamento no VSCode
                    print(f"Dados enviados: R:{roll:.2f} P:{pitch:.2f} Y:{yaw:.2f}")
                    
                except ValueError:
                    continue # Ignora linhas com texto (cabeçalhos)

# Executa a função
try:
    ler_e_enviar()
except KeyboardInterrupt:
    print("Simulação interrompida pelo usuário.")