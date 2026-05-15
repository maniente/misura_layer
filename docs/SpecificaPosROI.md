## Specifica Posizione ROI

La ROI viene definita nel file [data_acquisition_node.cpp](file:///home/maniente/ros2_humble_ws/misura_layer/src/data_acquisition_node.cpp) al punto 85. Essa viene definita come una scatola di dimensioni 2mm x 2mm x 10mm, centrata sull'asse y.  

attualmente quindi la ROI è fissa e sempre alla stessa distanza dalla base.

La modifica consiste nel introdurre una nuova modalità di definizione della ROI che sia dipendente dalla posizione del tool in modo tale che la ROI si sposti assieme al tool seguendolo lungo la traiettoria da percorrere.

Per cambiare la posizione della ROI, è necessario modificare le seguenti variabili nel punto 85:

* d0: distanza dall'asse x
* delta: larghezza della ROI (asse y)
* rsezione: profondità della ROI (asse z)

queste posizioni devono essere ricalcolate.

## Nuova Modalità di Definizione ROI

La nuova modalità di definizione della ROI consiste nell'utilizzare una nuova funzione che permetta di definire la ROI in modo tale che essa sia dipendente dalla posizione del tool.  

La posizione è quindi prima di tutto salvata in modo temporale sul nodo tf , c'è quindi bisogno di salvarsi un buffer delle vecchie posizioni .

ad ogni frame è poi necessario individuare la posizione del tool 3 cm indietro lungo la path eseguita dal tool stesso .

