import numpy as np
from scipy.io import savemat, loadmat

def extract_blocks(lines):
    blocks = []
    current_block = []
    i = 0
    while i < len(lines):
        line = lines[i]
        if line == "***************************************************************************************************************************************************************************************** \n" or i == len(lines) - 1:
            blocks.append(current_block)
            current_block = []
        else:
            current_block.append(line)
        i += 1
    del blocks[0]  # Remove the first empty block
    return blocks


def process_block(blocks):
    data = []
    for block in blocks:
        # Potrebbero essere molto utili nella parte di creazione del file .mat
        alpha = block[9].split()[1]
        beta = block[10].split()[1]

        # Estrazione delle derivate dei coefficienti di momento aerodinamico
        # dCmx, dCmy, dCmz sono le derivate dei coefficienti di momento aerodinamico
        # dCmxCG1_3, dCmyCG1_3, dCmzCG1_3 sono le derivate dei coefficienti di momento aerodinamico con le control surfaces
        dCmx = [float(x) for x in block[41].split()[2:4]]
        dCmxCG1_3 = [float(x) for x in block[41].split()[9:12]]
        dCmy = [float(x) for x in block[42].split()[2:4]]
        dCmyCG1_3 = [float(x) for x in block[42].split()[9:12]]
        dCmz = [float(x) for x in block[43].split()[2:4]]
        dCmzCG1_3 = [float(x) for x in block[43].split()[9:12]]
        dCm = np.array([dCmx, dCmy, dCmz])
        dCmCG1_3 = np.array([dCmxCG1_3, dCmyCG1_3, dCmzCG1_3])
        print("dCm: ", dCmx, dCmy, dCmz)
        

        # Estrazione delle derivate e dei valori dei coefficienti di forza aerodinamica
        # dCla, dCda sono le derivate dei coefficienti di forza aerodinamica rispetto all'angolo di attacco e al deflusso
        Cl = float(block[44].split()[1])                    # Io per sicurezza uno spazio lo metto per i coefficienti
        Cd = float(block[45].split()[1])                    # non so se servano. Evantualmente posso estrarli anche dal file .polar
        dCla = float(block[44].split()[2])                  # Servono anche quelli provenienti dai control groups?
        dCda = float(block[45].split()[2])

        # Creazione del dizionario dei dati
        data.append({
            "alpha": alpha,
            "beta": beta,
            "dCm": dCm,
            "dCmCG1_3": dCmCG1_3,
            "Cl": Cl,
            "Cd": Cd,
            "dCla": dCla,
            "dCda": dCda
        })
    
    print(data)
    
    return data


def main():

    f = open(".test\\Modello_APA_v6.stab", "r")

    lines = f.readlines()
    blocks = extract_blocks(lines)
    data = process_block(blocks)
    savemat(".test\\Modello_APA_v6.mat", {"data": data})
    f.close()

main()    