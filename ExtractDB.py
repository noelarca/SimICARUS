import numpy as np
from scipy.io import savemat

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


def reorder_data(data):
    records_list = []

    for (alpha, beta, rho, mach), record in data.items():
        # Creiamo un singolo dizionario (record) che unisce le 4 key e tutti i dati
        entry = {
            "alpha": alpha,
            "beta": beta,
            "rho": rho,
            "mach": mach,
            "CL": record["CL"],
            "dCL": record["dCL"],
            "CD": record["CD"],
            "dCD": record["dCD"],
            "CS": record["CS"],
            "dCS": record["dCS"],
            "Cl": record["Cl"],
            "dCl": record["dCl"],
            "Cm": record["Cm"],
            "dCm": record["dCm"],
            "Cn": record["Cn"],
            "dCn": record["dCn"],
        }
        records_list.append(entry)

    return records_list

def process_block(blocks):
    data = {}
    for block in blocks:
        mach = float(block[8].split()[1])
        alpha = float(block[9].split()[1])
        beta = float(block[10].split()[1])
        rho = float(block[11].split()[1])

        # Estrazione delle derivate dei coefficienti di momento aerodinamico
        # dCmx, dCmy, dCmz sono le derivate dei coefficienti di momento aerodinamico
        # dCmxCG1_3, dCmyCG1_3, dCmzCG1_3 sono le derivate dei coefficienti di momento aerodinamico con le control surfaces
        # le righe utili sono la 44(CL) 45(CD) 46(CS) 47(Cl) 48(Cm) 49(Cn)
        CL = float(block[43].split()[1])
        dCL = [float(x) for x in block[43].split()[2:10]]
        CD = float(block[44].split()[1])
        dCD = [float(x) for x in block[44].split()[2:10]]
        CS = float(block[45].split()[1])
        dCS = [float(x) for x in block[45].split()[2:10]]

        Cl = float(block[46].split()[1])
        dCl = [float(x) for x in block[46].split()[2:10]]
        Cm = float(block[47].split()[1])
        dCm = [float(x) for x in block[47].split()[2:10]]
        Cn = float(block[48].split()[1])
        dCn = [float(x) for x in block[48].split()[2:10]]

        # dCm = np.array([dCmx, dCmy, dCmz])
        # dCmCG1_3 = np.array([dCmxCG1_3, dCmyCG1_3, dCmzCG1_3])

        # Estrazione delle derivate e dei valori dei coefficienti di forza aerodinamica
        # dCla, dCda sono le derivate dei coefficienti di forza aerodinamica rispetto all'angolo di attacco e al deflusso
        #Cl = float(block[44].split()[1])                    # Io per sicurezza uno spazio lo metto per i coefficienti
        #Cd = float(block[45].split()[1])                    # non so se servano. Evantualmente posso estrarli anche dal file .polar
        #dCla = float(block[44].split()[2])                  # Servono anche quelli provenienti dai control groups?
        #dCda = float(block[45].split()[2])

        key = (alpha, beta, rho, mach)
        if key in data:
            raise ValueError(f"Duplicate data block for conditions {key}")
        data[key] = {
            "CL": CL,
            "dCL": dCL,
            "CD": CD,
            "dCD": dCD,
            "CS": CS,
            "dCS": dCS,
            "Cl": Cl,
            "dCl": dCl,
            "Cm": Cm,
            "dCm": dCm,
            "Cn": Cn,
            "dCn": dCn
        }

    return data


def main():
    fin= "Modello_APA_v6.stab"
    fout = "Modello_APA_v6.mat"
    with open(fin, "r", encoding="utf-8") as f:
        lines = f.readlines()
    blocks = extract_blocks(lines)
    # controllo estrazione blocchi
    for block in blocks:
        for line in block:
            print("", line)

    records = process_block(blocks)
    data = reorder_data(records)
    savemat(fout, {"data": data})

if __name__ == "__main__":
    main()



    # in matlab si usa la seguente logica:

    #load('Modello_APA_v6.mat');

#% con i valori target
#target_alpha = XXX;
#target_beta = XXX;
#target_mach = XXX;
#target_rho = XXX;

#% Adesso con data.alpha, data.beta, ecc. si può trovare il blocco associato
#idx = ([data.alpha] == target_alpha) &  ([data.beta] == target_beta) & ([data.mach] == target_mach) & ([data.rho] == target_rho);

#% con il blocco associato alla key di alpha, ecc trovi le derivate associate alla key
#blocco_giusto = data(idx);