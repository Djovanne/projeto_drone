package br.usp.poli.psi3442.djibridge

import android.app.Application
import android.content.Context
import android.util.Log

/**
 * Application base necessária para o carregamento antecipado das bibliotecas nativas do
 * DJI Mobile SDK V5 via `com.cySdkyc.clx.Helper.install(this)`.
 */
class BridgeApplication : Application() {

    override fun attachBaseContext(base: Context?) {
        super.attachBaseContext(base)
        try {
            com.cySdkyc.clx.Helper.install(this)
        } catch (t: Throwable) {
            Log.e(TAG, "Falha ao instalar Helper do DJI MSDK V5", t)
        }
    }

    companion object {
        private const val TAG = "BridgeApplication"
    }
}
