 //------------------------------------------------------------------------
/**
\file		GXBitmap.cpp
\brief		此类主要用于图像的显示和存储，图像显示和存储可以自适应黑白彩色相机，
图像存储可以存储为Bmp、Raw，对图像显示和存储进行了实现

*/
//------------------------------------------------------------------------
#include "GXBitmap.h"
#include <iostream>
#include <string>
#include <chrono>
//---------------------------------------------------------------------------------
/**
\brief   构造函数
\param   objCGXDevicePointer 图像设备指针
\param   pWnd 窗体指针
\return  无
*/
//----------------------------------------------------------------------------------
CGXBitmap::CGXBitmap(CGXDevicePointer& objCGXDevicePointer)
:m_hDC(NULL)
,m_bIsColor(false)
,m_bCheckSaveBmp(false)
,saveonce(false)
,m_nImageHeight(0)
,m_nImageWidth(0)
,m_pBmpInfo(NULL)
,m_pImageBuffer(NULL)
{
//	if ((objCGXDevicePointer.IsNull())||(NULL == pWnd))//原
//	{
//		throw std::runtime_error("Argument is error");
//	}
    if ((objCGXDevicePointer.IsNull()))
    {
        throw std::runtime_error("Argument is error");
    }

//	HWND hWnd = pWnd->m_hWnd;//原
//	if (!::IsWindow(hWnd))
//	{
//		throw std::runtime_error("The HWND must be form");
//	}

//	m_hDC  = ::GetDC(m_pWnd->m_hWnd);//原
	memset(m_chBmpBuf,0,sizeof(m_chBmpBuf));
	gxstring strValue = "";

	//获得图像宽度、高度等

	m_nImageWidth = (int64_t)objCGXDevicePointer->GetRemoteFeatureControl()->GetIntFeature("Width")->GetValue();
	m_nImageHeight = (int64_t)objCGXDevicePointer->GetRemoteFeatureControl()->GetIntFeature("Height")->GetValue();

	//获取是否为彩色相机
    __IsSupportColor(objCGXDevicePointer,m_bIsColor);
//    m_bIsColor=true;

	if (m_bIsColor)
	{
		__ColorPrepareForShowImg();
	} 
	else
	{
		__MonoPrepareForShowImg();
	}

    pool=new ThreadPool(20);

}

//---------------------------------------------------------------------------------
/**
\brief   析构函数

\return  无
*/
//----------------------------------------------------------------------------------
CGXBitmap::~CGXBitmap(void)
{
	//释放pDC
//	::ReleaseDC(m_pWnd->m_hWnd, m_hDC);//原
	if (m_pImageBuffer != NULL)
	{
		delete m_pImageBuffer;
        m_pImageBuffer = NULL;
    }
}

QSize CGXBitmap::GetPicSize()
{
    QSize picsize;
    picsize.setHeight(m_nImageHeight);
    picsize.setWidth(m_nImageWidth);
    return picsize;
}
///
/// \brief CGXBitmap::DoOnImageCaptured——回调函数
/// \param objImageDataPointer
/// \param pUserParam
///
void CGXBitmap::DoOnImageCaptured(CImageDataPointer &objCImageDataPointer, void *pUserParam)
{
///*
//    my_objCImageDataPointer=objCImageDataPointer;
//    auto start = std::chrono::high_resolution_clock::now();
    try
    {
        //进行显示刷新
        Show(objCImageDataPointer);

        //进行保存
        if (m_bCheckSaveBmp == TRUE)
        {
//            auto boundTask=std::bind(&CGXBitmap::SaveBmp,this,std::ref(objCImageDataPointer),"");
//            pool->enqueue(boundTask);
//            pool->enqueue(std::bind(&CGXBitmap::SaveBmp,this,std::ref(objCImageDataPointer),""));
//            std::thread(std::bind(&CGXBitmap::SaveBmp,this,objCImageDataPointer,"")).detach();//后续升级为线程池
            SaveBmp(objCImageDataPointer);//在使用固态硬盘的时候可以单线程
        }
        if(saveonce)
        {
            if(oncename=="")//如果名称为空则多线程保存
            {
                std::thread(std::bind(&CGXBitmap::SaveBmp,this,objCImageDataPointer,oncename)).detach();
            }
            else//否则同线程保存，防止读取失败
            {
                SaveBmp(objCImageDataPointer,oncename);
            }
            saveonce=false;
        }
    }
    catch (CGalaxyException)
    {
        //do nothing
    }
    catch (std::exception)
    {
        //do nothing
    }
//    auto end = std::chrono::high_resolution_clock::now();
//    std::chrono::duration<double> duration = end - start;
//    std::cout << "运行时间: " << duration.count() << " 秒" << std::endl;
//*/
//    if (m_bCheckSaveBmp == TRUE)
//    {
        //            auto boundTask=std::bind(&CGXBitmap::SaveBmp,this,std::ref(objCImageDataPointer),"");
        //            pool->enqueue(boundTask);
//           pool->enqueue(std::bind(&CGXBitmap::SaveBmp,this,std::ref(objCImageDataPointer),""));
        //            std::thread(std::bind(&CGXBitmap::SaveBmp,this,objCImageDataPointer,"")).detach();//后续升级为线程池
//        SaveBmp(objCImageDataPointer);//在使用固态硬盘的时候可以单线程
//    }
}

//----------------------------------------------------------------------------------
/**
\brief     判断PixelFormat是否为8位
\param     emPixelFormatEntry 图像数据格式
\return    true为8为数据，false为非8位数据
*/
//----------------------------------------------------------------------------------
bool CGXBitmap::__IsPixelFormat8(GX_PIXEL_FORMAT_ENTRY emPixelFormatEntry)
{
	bool bIsPixelFormat8 = false;
	const unsigned  PIXEL_FORMATE_BIT = 0x00FF0000;  ///<用于与当前的数据格式进行与运算得到当前的数据位数
	unsigned uiPixelFormatEntry = (unsigned)emPixelFormatEntry;
	if ((uiPixelFormatEntry & PIXEL_FORMATE_BIT) == GX_PIXEL_8BIT)
	{
		bIsPixelFormat8 = true;
	}
	return bIsPixelFormat8;
}


//----------------------------------------------------------------------------------
/**
\brief     通过GX_PIXEL_FORMAT_ENTRY获取最优Bit位
\param     emPixelFormatEntry 图像数据格式
\return    最优Bit位
*/
//----------------------------------------------------------------------------------
GX_VALID_BIT_LIST CGXBitmap::GetBestValudBit(GX_PIXEL_FORMAT_ENTRY emPixelFormatEntry)
{
	GX_VALID_BIT_LIST emValidBits = GX_BIT_0_7;
	switch (emPixelFormatEntry)
	{
	case GX_PIXEL_FORMAT_MONO8:
	case GX_PIXEL_FORMAT_BAYER_GR8:
	case GX_PIXEL_FORMAT_BAYER_RG8:
	case GX_PIXEL_FORMAT_BAYER_GB8:
	case GX_PIXEL_FORMAT_BAYER_BG8:
		{
			emValidBits = GX_BIT_0_7;
			break;
		}
	case GX_PIXEL_FORMAT_MONO10:
	case GX_PIXEL_FORMAT_BAYER_GR10:
	case GX_PIXEL_FORMAT_BAYER_RG10:
	case GX_PIXEL_FORMAT_BAYER_GB10:
	case GX_PIXEL_FORMAT_BAYER_BG10:
		{
			emValidBits = GX_BIT_2_9;
			break;
		}
	case GX_PIXEL_FORMAT_MONO12:
	case GX_PIXEL_FORMAT_BAYER_GR12:
	case GX_PIXEL_FORMAT_BAYER_RG12:
	case GX_PIXEL_FORMAT_BAYER_GB12:
	case GX_PIXEL_FORMAT_BAYER_BG12:
		{
			emValidBits = GX_BIT_4_11;
			break;
		}
	case GX_PIXEL_FORMAT_MONO14:
		{
			//暂时没有这样的数据格式待升级
			break;
		}
	case GX_PIXEL_FORMAT_MONO16:
	case GX_PIXEL_FORMAT_BAYER_GR16:
	case GX_PIXEL_FORMAT_BAYER_RG16:
	case GX_PIXEL_FORMAT_BAYER_GB16:
	case GX_PIXEL_FORMAT_BAYER_BG16:
		{
			//暂时没有这样的数据格式待升级
			break;
		}
	default:
		break;
    }
    return emValidBits;
}

//---------------------------------------------------------------------------------
/**
\brief   为彩色相机图像显示准备资源

\return  无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::__ColorPrepareForShowImg()
{
	//--------------------------------------------------------------------
	//---------------------------初始化bitmap头---------------------------
	m_pBmpInfo								= (BITMAPINFO *)m_chBmpBuf;
	m_pBmpInfo->bmiHeader.biSize			= sizeof(BITMAPINFOHEADER);
	m_pBmpInfo->bmiHeader.biWidth			= (LONG)m_nImageWidth;
	m_pBmpInfo->bmiHeader.biHeight			= (LONG)m_nImageHeight;

	m_pBmpInfo->bmiHeader.biPlanes			= 1;
	m_pBmpInfo->bmiHeader.biBitCount        = 24;
	m_pBmpInfo->bmiHeader.biCompression		= BI_RGB;
	m_pBmpInfo->bmiHeader.biSizeImage		= 0;
	m_pBmpInfo->bmiHeader.biXPelsPerMeter	= 0;
	m_pBmpInfo->bmiHeader.biYPelsPerMeter	= 0;
	m_pBmpInfo->bmiHeader.biClrUsed			= 0;
	m_pBmpInfo->bmiHeader.biClrImportant	= 0;
}

//---------------------------------------------------------------------------------
/**
\brief   为黑白相机图像显示准备资源

\return  无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::__MonoPrepareForShowImg()
{
	//---------------------------------------------------------------------
	//----------------------初始化bitmap头---------------------------------
	m_pBmpInfo								= (BITMAPINFO *)m_chBmpBuf;
	m_pBmpInfo->bmiHeader.biSize			= sizeof(BITMAPINFOHEADER);
	m_pBmpInfo->bmiHeader.biWidth			= (LONG)m_nImageWidth;
	m_pBmpInfo->bmiHeader.biHeight			= (LONG)m_nImageHeight;	

	m_pBmpInfo->bmiHeader.biPlanes			= 1;
	m_pBmpInfo->bmiHeader.biBitCount		= 8; // 黑白图像为8
	m_pBmpInfo->bmiHeader.biCompression		= BI_RGB;
	m_pBmpInfo->bmiHeader.biSizeImage		= 0;
	m_pBmpInfo->bmiHeader.biXPelsPerMeter	= 0;
	m_pBmpInfo->bmiHeader.biYPelsPerMeter	= 0;
	m_pBmpInfo->bmiHeader.biClrUsed			= 0;
	m_pBmpInfo->bmiHeader.biClrImportant	= 0;

	// 黑白图像需要初始化调色板
	for(int i=0;i<256;i++)
	{
		m_pBmpInfo->bmiColors[i].rgbBlue	=i;
		m_pBmpInfo->bmiColors[i].rgbGreen	=i;
		m_pBmpInfo->bmiColors[i].rgbRed		=i;
		m_pBmpInfo->bmiColors[i].rgbReserved=0;
	}

	//为经过翻转后的图像数据分配空间
	if (m_pImageBuffer != NULL)
	{
		delete m_pImageBuffer;
		m_pImageBuffer = NULL;
	}

	m_pImageBuffer = new BYTE[(size_t)(m_nImageWidth * m_nImageHeight)];
	if (m_pImageBuffer == NULL)
	{
		throw std::runtime_error("Fail to allocate memory");
	}
}

//----------------------------------------------------------------------------------
/**
\brief     判断是否兼容
\param     pBmpInfo BITMAPINFO指针
\param     nWidth 图像宽
\param     nHeight 图像高
\return    true为一样，false不一样
*/
//----------------------------------------------------------------------------------
bool CGXBitmap::__IsCompatible(BITMAPINFO *pBmpInfo, uint64_t nWidth, uint64_t nHeight)
{
	if (pBmpInfo == NULL
		|| pBmpInfo->bmiHeader.biHeight != nHeight
		|| pBmpInfo->bmiHeader.biWidth != nWidth
		)
	{
		return false;
	}
	return true;
}

//----------------------------------------------------------------------------------
/**
\brief     检查图像是否改变并更新Buffer并为图像显示准备资源
\param     objCImageDataPointer  图像数据对象
\return    无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::__UpdateBitmap(CImageDataPointer& objCImageDataPointer)
{
	if (!__IsCompatible(m_pBmpInfo, objCImageDataPointer->GetWidth(), objCImageDataPointer->GetHeight()))
	{
		m_nImageWidth = objCImageDataPointer->GetWidth();
		m_nImageHeight = objCImageDataPointer->GetHeight();
		if (m_bIsColor)
		{
			__ColorPrepareForShowImg();
		} 
		else
		{
			__MonoPrepareForShowImg();
		}
	}
}

//---------------------------------------------------------------------------------
/**
\brief   将m_pBufferRGB中图像显示到界面
\param   pBuffer  图像数据Buffer指针
\return  无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::__DrawImg(BYTE* pBuffer)
{
	int nWndWidth  = 0;
	int nWndHeight = 0;

	// 为画图做准备
	RECT objRect;
//	m_pWnd->GetClientRect(&objRect);	//原
	nWndWidth  = objRect.right - objRect.left;
	nWndHeight = objRect.bottom - objRect.top;

	// 必须调用该语句，否则图像出现水纹
	::SetStretchBltMode(m_hDC, COLORONCOLOR);
	::StretchDIBits(m_hDC,
		0,						
		0,
		nWndWidth,
		nWndHeight,
		0,
		0,
		(int)m_nImageWidth,
		(int)m_nImageHeight,
		pBuffer,
		m_pBmpInfo,
		DIB_RGB_COLORS,
		SRCCOPY
		);
}

//---------------------------------------------------------------------------------
/**
\brief   将m_pBufferRGB中图像显示到界面
\param   pBuffer         图像数据Buffer指针
\param   strDeviceSNFPS  设备帧率序列号
\return  无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::__DrawImg(BYTE* pBuffer, char* strDeviceSNFPS)
{
	
	int nWndWidth  = 0;
	int nWndHeight = 0;

	// 为画图做准备
	RECT objRect;
//	m_pWnd->GetClientRect(&objRect);	//原
	nWndWidth  = objRect.right - objRect.left;
	nWndHeight = objRect.bottom - objRect.top;

	HDC      objMemDC = ::CreateCompatibleDC(m_hDC);
	HBITMAP  objMemBmp= CreateCompatibleBitmap(m_hDC, nWndWidth, nWndHeight);
	::SelectObject(objMemDC,objMemBmp);

	// 必须调用该语句，否则图像出现水纹
	::SetStretchBltMode(objMemDC, COLORONCOLOR);
	::StretchDIBits(objMemDC,
		0,						
		0,
		nWndWidth,
		nWndHeight,
		0,
		0,
		(int)m_nImageWidth,
		(int)m_nImageHeight,
		pBuffer,
		m_pBmpInfo,
		DIB_RGB_COLORS,
		SRCCOPY
		);

	TextOut(objMemDC,0,0,strDeviceSNFPS,(int)strlen(strDeviceSNFPS));
	StretchBlt(m_hDC,
		0,
		0,
		nWndWidth,
		nWndHeight,
		objMemDC,
		0,
		0,
		nWndWidth,
		nWndHeight,
		SRCCOPY);

	::DeleteDC(objMemDC);
	DeleteObject(objMemBmp);
}
//----------------------------------------------------------------------------------
/**
\brief     计算宽度所占的字节数
\param     nWidth  图像宽度
\param     bIsColor  是否是彩色相机
\return    图像一行所占的字节数
*/
//----------------------------------------------------------------------------------
int64_t CGXBitmap::__GetStride(int64_t nWidth, bool bIsColor)
{
	return bIsColor ? nWidth * 3 : nWidth;
}

//----------------------------------------------------------------------------------
/**
\brief     用于显示图像
\param     objCImageDataPointer  图像数据对象
\return    无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::Show(CImageDataPointer& objCImageDataPointer)
{
//    std::cout<<"Show"<<std::this_thread::get_id()<<std::endl;
    GX_VALID_BIT_LIST emValidBits = GX_BIT_0_7;
    BYTE* pBuffer = NULL;

    if (objCImageDataPointer.IsNull())
    {
        throw std::runtime_error("NULL pointer dereferenced");
    }

    //检查图像是否改变并更新Buffer
    __UpdateBitmap(objCImageDataPointer);

    emValidBits = GetBestValudBit(objCImageDataPointer->GetPixelFormat());
    if (m_bIsColor)
    {
        pBuffer = (BYTE*)objCImageDataPointer->ConvertToRGB24(emValidBits, GX_RAW2RGB_NEIGHBOUR, true);
//		__DrawImg(pBuffer);
    }
    else
    {
        if (__IsPixelFormat8(objCImageDataPointer->GetPixelFormat()))
        {
            pBuffer = (BYTE*)objCImageDataPointer->GetBuffer();
        }
        else
        {
            pBuffer = (BYTE*)objCImageDataPointer->ConvertToRaw8(emValidBits);
        }

        // 黑白相机需要翻转数据后显示
//        for(int i =0;i <m_nImageHeight;i++)
//        {
//            memcpy(m_pImageBuffer+i*m_nImageWidth, pBuffer+(m_nImageHeight-i-1)*m_nImageWidth,(size_t)m_nImageWidth);
//        }
        //qt不需要翻转显示
        emit ShowCallback(pBuffer);//发送qt信号
    }

}

//----------------------------------------------------------------------------------
/**
\brief     用于显示图像
\param     objCImageDataPointer  图像数据对象
\param     strDeviceSNFPS        图像帧率序列号
\return    无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::ShowWithFPS(CImageDataPointer& objCImageDataPointer,char* strDeviceSNFPS)
{
	GX_VALID_BIT_LIST emValidBits = GX_BIT_0_7;
	BYTE* pBuffer = NULL;

	if (objCImageDataPointer.IsNull())
	{
		throw std::runtime_error("NULL pointer dereferenced");
	}

	//检查图像是否改变并更新Buffer
	__UpdateBitmap(objCImageDataPointer);

	emValidBits = GetBestValudBit(objCImageDataPointer->GetPixelFormat());
	if (m_bIsColor)
	{
		pBuffer = (BYTE*)objCImageDataPointer->ConvertToRGB24(emValidBits, GX_RAW2RGB_NEIGHBOUR, true);
//		__DrawImg(pBuffer,strDeviceSNFPS);
	}
	else
	{
		if (__IsPixelFormat8(objCImageDataPointer->GetPixelFormat()))
		{
			pBuffer = (BYTE*)objCImageDataPointer->GetBuffer();
		}
		else
		{
			pBuffer = (BYTE*)objCImageDataPointer->ConvertToRaw8(emValidBits);
		}

		// 黑白相机需要翻转数据后显示
		for(int i =0;i <m_nImageHeight;i++)
		{
			memcpy(m_pImageBuffer + i * m_nImageWidth, pBuffer + (m_nImageHeight - i -1) * m_nImageWidth,(size_t)m_nImageWidth);
		}

//		__DrawImg(m_pImageBuffer,strDeviceSNFPS);
	}
	
}

//----------------------------------------------------------------------------------
/**
\brief     用于图像处理后并显示图像
\param     objCfg  图像处理调节参数对象
\param     objCImageDataPointer  图像数据对象
\return    无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::ShowImageProcess(CImageProcessConfigPointer& objCfg,CImageDataPointer& objCImageDataPointer)
{
	if ((objCfg.IsNull())||(objCImageDataPointer.IsNull()))
	{
		throw std::runtime_error("NULL pointer dereferenced");
	}

	//检查图像是否改变并更新Buffer
	__UpdateBitmap(objCImageDataPointer);

	BYTE* pBuffer = (BYTE*)objCImageDataPointer->ImageProcess(objCfg);

	if (m_bIsColor)
	{
//		__DrawImg(pBuffer);
	}
	else
	{
		// 黑白相机需要翻转数据后显示
		for(int i =0;i <m_nImageHeight;i++)
		{
			memcpy(m_pImageBuffer + i * m_nImageWidth, pBuffer + (m_nImageHeight - i -1) * m_nImageWidth,(size_t)m_nImageWidth);
		}

//		__DrawImg(m_pImageBuffer);
	}
}

//----------------------------------------------------------------------------------
/**
\brief     存储Bmp图像
\param     objCImageDataPointer  图像数据对象
\param     strFilePath  显示图像文件名
\return    无
*/
//----------------------------------------------------------------------------------
std::string WORD2string(WORD w)//字符数据转换
{
    char tmpbuff[16];
    sprintf(tmpbuff,"%d",w);
    std::string res=tmpbuff;
    return res;
}
void CGXBitmap::SaveBmp(CImageDataPointer& objCImageDataPointer,std::string savename)
{
    std::string strFilePath = "";          ///< 图像保存路径名称
    strFilePath+=m_strSavePath+"/";

    //获取当前时间为图像保存的默认名称
    if(savename!="")
    {
        strFilePath+=savename;
        strFilePath+=".bmp";
        oncename="";//每次执行单次保存后清空单次保存名称
    }
    else if(count_save)
    {
        if(count<10)
        {
            strFilePath+="0";
        }
        strFilePath+=std::to_string(count)+".bmp";
        count++;
    }
    else
    {
        SYSTEMTIME   sysTime;                   ///< 系统时间
        GetLocalTime(&sysTime);
//        strFilePath+=WORD2string(sysTime.wYear)+"_"+WORD2string(sysTime.wMonth)  +"_"+WORD2string(sysTime.wDay)+"_"+WORD2string(sysTime.wHour)+"_"+WORD2string(sysTime.wMinute)+"_"+WORD2string(sysTime.wSecond)+"_"+WORD2string(sysTime.wMilliseconds);
//        strFilePath+=".bmp";
        strFilePath+=str(boost::format("%04d_%02d_%02d_%02d_%02d_%02d_%03d.bmp") %
                           sysTime.wYear % sysTime.wMonth % sysTime.wDay %
                           sysTime.wHour % sysTime.wMinute % sysTime.wSecond % sysTime.wMilliseconds);

    }

    GX_VALID_BIT_LIST emValidBits = GX_BIT_0_7;
    BYTE* pBuffer = NULL;

    ///////////////

    BYTE *saveBuffer=NULL;//多线程黑白图像反转用临时图像（多线程不能用类中定义的存图地址，也不能直接保存获取的图像，必须临时开辟内存进行缓冲，否则会重影）
    saveBuffer=new BYTE[(size_t)m_nImageWidth*m_nImageHeight];
    if (saveBuffer == NULL)
    {
        throw std::runtime_error("Fail to allocate memory");
        m_bCheckSaveBmp=false;
        return;
    }

    if ((objCImageDataPointer.IsNull())||(strFilePath == ""))
    {
        throw std::runtime_error("Argument is error");
    }

    //检查图像是否改变并更新Buffer
    __UpdateBitmap(objCImageDataPointer);

    emValidBits = GetBestValudBit(objCImageDataPointer->GetPixelFormat());

    if (m_bIsColor)
    {
        pBuffer = (BYTE*)objCImageDataPointer->ConvertToRGB24(emValidBits, GX_RAW2RGB_NEIGHBOUR, true);
    }
    else
    {
        if (__IsPixelFormat8(objCImageDataPointer->GetPixelFormat()))
        {
            pBuffer = (BYTE*)objCImageDataPointer->GetBuffer();
        }
        else
        {
            pBuffer = (BYTE*)objCImageDataPointer->ConvertToRaw8(emValidBits);
        }

        /////////////////////
        // 黑白相机需要翻转数据后保存
        for(int i =0;i < m_nImageHeight;i++)
        {
            memcpy(saveBuffer + i * m_nImageWidth, pBuffer + (m_nImageHeight - i -1) * m_nImageWidth,(size_t)m_nImageWidth);
        }
        pBuffer = saveBuffer;
    }

    DWORD		         dwImageSize = (DWORD)(__GetStride(m_nImageWidth,m_bIsColor) * m_nImageHeight);
    BITMAPFILEHEADER     stBfh	     = {0};
    DWORD		         dwBytesRead = 0;

    stBfh.bfType	= (WORD)'M' << 8 | 'B';			 //定义文件类型
    stBfh.bfOffBits = m_bIsColor ?sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER)
        :sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER) + (256 * 4);	//定义文件头大小true为彩色,false为黑白
    stBfh.bfSize	= stBfh.bfOffBits + dwImageSize; //文件大小

    DWORD dwBitmapInfoHeader = m_bIsColor ?sizeof(BITMAPINFOHEADER)
        :sizeof(BITMAPINFOHEADER) + (256 * 4);	//定义BitmapInfoHeader大小true为彩色,false为黑白

    //创建文件
    HANDLE hFile = ::CreateFile(strFilePath.c_str(),
        GENERIC_WRITE,
        0,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);

    if (hFile == INVALID_HANDLE_VALUE)
    {
        throw std::runtime_error("Handle is invalid");
    }

    ::WriteFile(hFile, &stBfh, sizeof(BITMAPFILEHEADER), &dwBytesRead, NULL);
    ::WriteFile(hFile, m_pBmpInfo, dwBitmapInfoHeader, &dwBytesRead, NULL); //黑白和彩色自适应
    ::WriteFile(hFile, pBuffer, dwImageSize, &dwBytesRead, NULL);

    CloseHandle(hFile);
    delete[] saveBuffer;
}

//----------------------------------------------------------------------------------
/**
\brief     存储Raw图像
\param     objCImageDataPointer  图像数据对象
\param     strFilePath  显示图像文件名
\return    无
*/
//----------------------------------------------------------------------------------
void CGXBitmap::SaveRaw(CImageDataPointer& objCImageDataPointer,const std::string& strFilePath)
{
	if ((objCImageDataPointer.IsNull())||(strFilePath == ""))
	{
		throw std::runtime_error("Argument is error");
	}

	//检查图像是否改变并更新Buffer
	__UpdateBitmap(objCImageDataPointer);

	DWORD   dwImageSize = (DWORD)objCImageDataPointer->GetPayloadSize();  // 写入文件的长度
	DWORD   dwBytesRead = 0;                // 文件读取的长度

	BYTE* pbuffer = (BYTE*)objCImageDataPointer->GetBuffer();
	if (!m_bIsColor)
	{
		// 黑白相机需要翻转数据后显示
		for(int i =0;i < m_nImageHeight;i++)
		{
			memcpy(m_pImageBuffer + i * m_nImageWidth, pbuffer + (m_nImageHeight - i -1) * m_nImageWidth,(size_t)m_nImageWidth);
		}
		pbuffer = m_pImageBuffer;
	}

	// 创建文件
	HANDLE hFile = ::CreateFile(strFilePath.c_str(),
		GENERIC_WRITE,
		FILE_SHARE_READ,
		NULL,
		CREATE_ALWAYS,														
		FILE_ATTRIBUTE_NORMAL,
		NULL);

	if (hFile == INVALID_HANDLE_VALUE)   // 创建失败则返回
	{
		throw std::runtime_error("Handle is invalid");
	}
	else                                 // 保存Raw图像          
	{ 
		::WriteFile(hFile, pbuffer, dwImageSize, &dwBytesRead, NULL);
		CloseHandle(hFile);
	}
}

//----------------------------------------------------------------------------------
/**
\brief     是否支持彩色
\param     objCGXDevicePointer  [in]    设备句柄
\param     bIsColorFilter       [out]   是否支持彩色

\return
*/
//----------------------------------------------------------------------------------
void CGXBitmap::__IsSupportColor(CGXDevicePointer& objCGXDevicePointer, bool &bIsColorFilter)
{
    GX_STATUS emStatus          = GX_STATUS_SUCCESS;
    bool      bIsImplemented    = false;
    bool      bIsMono           = false;
    gxstring  strPixelFormat    = "";

    strPixelFormat = objCGXDevicePointer->GetRemoteFeatureControl()->GetEnumFeature("PixelFormat")->GetValue();
    strPixelFormat.substr(0,4);

    if(0 == memcmp(strPixelFormat.c_str(),"Mono",4))
    {
        bIsMono = true;
    }
    else
    {
        bIsMono = false;
    }

    bIsImplemented = objCGXDevicePointer->GetRemoteFeatureControl()->IsImplemented("PixelColorFilter");

    // 若当前为非黑白且支持PixelColorFilter则为彩色
    if((!bIsMono) && (bIsImplemented))
    {
        bIsColorFilter = true;
    }
    else
    {
        bIsColorFilter = false;
    }
}
///
/// \brief CGXBitmap::SetSavePath——设置保存路径
/// \param SavePath——输入图像保存路径
///
void CGXBitmap::SetSavePath(std::string SavePath)
{
    m_strSavePath=SavePath;
}

std::string CGXBitmap::GetSavepath()
{
    return m_strSavePath;
}
///
/// \brief CGXBitmap::SetSave——设置是否保存
/// \param save——bool true是保存，false不保存
///
void CGXBitmap::SetSave(bool save)
{
    m_bCheckSaveBmp=save;
}

void CGXBitmap::SaveOnce(std::string savename)
{
    saveonce=true;
    oncename=savename;
}
///设置是否使用计数存图
void CGXBitmap::SetCount(bool c)
{
    count_save=c;
    ReCount();
}
///存图重新计数
void CGXBitmap::ReCount()
{
    count=0;
}
